# Read-only live capture contract: no AOV, no model edits, no commands to robot.
import os as _os, json as _json, hashlib as _hash
from pathlib import Path as _Path
import omni.physx as _px
import omni.replicator.core as _rep
import carb as _carb
from pxr import Usd as _Usd, UsdGeom as _UG
from PIL import Image as _Image
_o=_Path(_os.environ['RESPONSE_DIR']); _left='/World/a0509/link_6/tool0/left_Camera'
_map={str(getattr(c,'prim_path',getattr(c,'_prim_path',''))):c for c in cameras.values()}
assert _left in _map, 'Left camera not found'
_cam=_map[_left]; _prim=stage.GetPrimAtPath(_left); _uc=_UG.Camera(_prim)
def _val(v):
    if v is None or isinstance(v,(str,int,float,bool)):return v
    try:return [_val(x) for x in v]
    except (TypeError,ValueError):return str(v)
def _attrs(p):
    rows={}
    for a in p.GetAttributes():
        try:rows[a.GetName()]=dict(value=_val(a.Get()),type=str(a.GetTypeName()),authored=bool(a.HasAuthoredValueOpinion()))
        except Exception as e:rows[a.GetName()]={'error':repr(e)}
    return rows
def _mat(p):return np.asarray(_UG.XformCache(_Usd.TimeCode.Default()).GetLocalToWorldTransform(p),dtype=float).T
def _optional(method):
    try:return _val(getattr(_cam,method)())
    except Exception as e:return {'unavailable':repr(e)}
_products=[]
for p in stage.Traverse():
    if p.GetTypeName()=='RenderProduct':
        r=p.GetRelationship('camera')
        if r and _left in [str(x) for x in r.GetTargets()]:
            _products.append(dict(path=str(p.GetPath()),resolution=_val(p.GetAttribute('resolution').Get()),attributes=_attrs(p)))
_rp=str(_optional('get_render_product_path'))
if _rp not in [p['path'] for p in _products]:
    _candidates=[p['path'] for p in _products if p['resolution']==[1280,720]]
    assert len(_candidates)==1, ('ambiguous left render product',_products)
    _rp=_candidates[0]
_lights=[]
for p in stage.Traverse():
    if p.GetTypeName() not in ('DistantLight','DomeLight'):continue
    m=_mat(p); v=m[:3,:3]@np.array([0.,0.,-1.]); v/=np.linalg.norm(v)
    _lights.append(dict(path=str(p.GetPath()),type=str(p.GetTypeName()),attributes=_attrs(p),world_matrix=m.tolist(),world_minus_z=v.tolist()))
_s=_carb.settings.get_settings()
_keys=['/rtx/post/tonemap/'+k for k in ('op','filmIso','cameraShutter','fNumber','exposureTime','enableSrgbToGamma','cm2Factor','colorMode')]+['/rtx/post/autoExposure/enabled','/rtx/post/histogram/enabled','/rtx/rendermode']
_j=dict(camera_path=_left,wrapper_type=type(_cam).__name__,frequency=_optional('get_frequency'),resolution=_optional('get_resolution'),K=np.asarray(_cam.get_intrinsics_matrix()).tolist(),clipping_range=list(_uc.GetClippingRangeAttr().Get()),projection=str(_uc.GetProjectionAttr().Get()),camera_attributes=_attrs(_prim),applied_schemas=list(_prim.GetAppliedSchemas()),distortion_methods={n:_optional(n) for n in ('get_projection_type','get_lens_distortion_model','get_opencv_pinhole_properties','get_opencv_fisheye_properties') if callable(getattr(_cam,n,None))},render_products=_products,selected_render_product=_rp,lights=_lights,rtx_settings={k:_val(_s.get(k)) for k in _keys},frames=[])
def _save():(_o/'isaac_contract.json').write_text(_json.dumps(_j,indent=2,default=str,allow_nan=False))
_save()
_ticks=[]; _sub=_px.get_physx_interface().subscribe_physics_step_events(lambda dt:_ticks.append(float(dt)))
timeline.pause(); _t=float(timeline.get_current_time()); _q=np.asarray(robot.get_joint_positions()).copy(); _m=_mat(_prim)
def _render():
    _rep.orchestrator.step(rt_subframes=4,delta_time=0.,pause_timeline=True)
    assert len(_ticks)==0 and abs(float(timeline.get_current_time())-_t)<1e-9, 'diagnostic advanced physics or timeline'
def _image_info(a):
    a=np.asarray(a); info=dict(shape=list(a.shape),dtype=str(a.dtype),finite=bool(np.isfinite(a).all()))
    if a.size and info['finite']:info.update(min=float(a.min()),max=float(a.max()))
    return info
def _u8(a):
    a=np.asarray(a)
    if a.ndim!=3 or a.shape[:2]!=(720,1280) or a.shape[2]<3 or not np.isfinite(a).all():return None
    a=a[:,:,:3]
    if a.dtype==np.uint8:return np.ascontiguousarray(a)
    # No range inference from scene brightness: float normalized is a diagnostic convention only.
    if np.issubdtype(a.dtype,np.floating) and a.min()>=0 and a.max()<=1:return np.rint(a*255).astype(np.uint8)
    return None
_ann=None
try:
    # Original wrapper first, before attaching our independent RGB annotator.
    for k in range(3):
        _render(); a=np.asarray(_cam.get_rgba()).copy(); b=_u8(a)
        f=_cam.get_current_frame(); row=dict(mode='wrapper_only',index=k,wrapper=_image_info(a),metadata={n:str(f.get(n)) for n in ('rendering_frame','rendering_time')})
        if b is not None:_Image.fromarray(b).save(_o/f'wrapper_only_{k}.png');row['rgb_sha256']=_hash.sha256(b.tobytes()).hexdigest()
        _j['frames'].append(row);_save()
    _ann=_rep.AnnotatorRegistry.get_annotator('rgb');_ann.attach([_rp])
    for k in range(3):
        _render(); a=np.asarray(_cam.get_rgba()).copy(); raw=_ann.get_data(); raw=raw['data'] if isinstance(raw,dict) else raw; b=np.asarray(raw).copy(); x,y=_u8(a),_u8(b)
        row=dict(mode='wrapper_and_rgb',index=k,wrapper=_image_info(a),annotator=_image_info(b),wrapper_vs_annotator_mae=None)
        if x is not None:_Image.fromarray(x).save(_o/f'wrapper_with_rgb_{k}.png')
        if y is not None:_Image.fromarray(y).save(_o/f'annotator_{k}.png')
        if x is not None and y is not None:row['wrapper_vs_annotator_mae']=float(np.abs(x.astype(float)-y.astype(float)).mean()/255)
        _j['frames'].append(row);_save()
finally:
    if _ann is not None:_ann.detach()
    _j.update(physics_ticks=len(_ticks),timeline_delta_s=float(timeline.get_current_time())-_t,max_joint_delta=float(np.max(np.abs(np.asarray(robot.get_joint_positions())-_q))),max_camera_matrix_delta=float(np.max(np.abs(_mat(_prim)-_m))))
    _save();_sub=None
assert _j['physics_ticks']==0 and abs(_j['timeline_delta_s'])<1e-9 and _j['max_joint_delta']<=1e-7 and _j['max_camera_matrix_delta']<=1e-6
