import os as _os, json as _json, hashlib as _hash, time as _time
from pathlib import Path as _Path
from pxr import Usd as _Usd, UsdGeom as _UG, Gf as _Gf
from PIL import Image as _Image
import omni.physx as _px
_out=_Path(_os.environ['RESPONSE_DIR'])
_path='/World/a0509/link_6/tool0/left_Camera'
_prim=stage.GetPrimAtPath(_path)
assert _prim.IsValid() and _prim.IsA(_UG.Camera), _path
_mapping={str(k):str(getattr(c,'prim_path',getattr(c,'_prim_path',''))) for k,c in cameras.items()}
_matches=[k for k,v in _mapping.items() if v==_path]
assert len(_matches)==1, f'Left camera not uniquely resolved: {_mapping}'
_cam=cameras[_matches[0]]
_out.joinpath('config.json').write_text(_json.dumps({'mapping':_mapping,'selected':_matches[0],'path':_path,'frequency':float(_cam.get_frequency()),'target_collection_hz':10,'diagnostic_only':True},indent=2))
assert abs(float(_cam.get_frequency())-10)<1e-6, 'Original frequency is not 10 Hz; no automatic change'
_ticks=[]; _sub=_px.get_physx_interface().subscribe_physics_step_events(lambda dt:_ticks.append(float(dt)))
timeline.set_looping(False); timeline.set_end_time(max(float(timeline.get_end_time()),float(timeline.get_current_time())+60.))
_marker='/World/LeftCameraAuditMarker'
assert not stage.GetPrimAtPath(_marker).IsValid()
with _Usd.EditContext(stage,stage.GetSessionLayer()):
    _sphere=_UG.Sphere.Define(stage,_marker); _sphere.CreateRadiusAttr(.035); _sphere.CreateDisplayColorAttr([_Gf.Vec3f(1.,0.,1.)]); _op=_UG.Xformable(_sphere).AddTranslateOp()
_rows=[]; _prev=None; _old_stamp=None; _origin=None
try:
    for _k in range(180):
        # World-space marker, camera optical -Z, alternate center/side every 12 updates.
        _mat=_UG.XformCache(_Usd.TimeCode.Default()).GetLocalToWorldTransform(_prim)
        _phase=(_k//12)%2; _pos=_mat.Transform(_Gf.Vec3d(.09 if _phase else 0.,0.,-.30))
        with _Usd.EditContext(stage,stage.GetSessionLayer()): _op.Set(_pos)
        _n=len(_ticks); _before=float(timeline.get_current_time()); simulation_app.update(); _after=float(timeline.get_current_time())
        _r={'index':_k,'warmup':_k<36,'marker_phase':_phase,'marker_world':list(_pos),'time_before':_before,'time_after':_after,'step_count':len(_ticks),'physics_steps':len(_ticks)-_n,'qpos':np.asarray(robot.get_joint_positions()).tolist(),'objects':{str(k):[np.asarray(v).tolist() for v in c.get_world_pose()] for k,c in runtime.target_cubes.items()}}
        if _k==36: _origin=len(_ticks)
        _r['scheduled_capture']=_origin is not None and (len(_ticks)-_origin)%6==0 and len(_ticks)>_n
        try:
            _f=_cam.get_current_frame(); _r['stamp']=str(_f.get('rendering_frame')); _r['rendering_time']=float(_f['rendering_time']) if _f.get('rendering_time') is not None else None
            _r['stamp_changed']=_old_stamp is not None and _r['stamp']!=_old_stamp; _old_stamp=_r['stamp']
            for _name,_raw in [('annotator',_cam.get_rgba()),('frame_rgb',_f.get('rgb'))]:
                _a=np.asarray(_raw)
                if _a.ndim!=3 or _a.shape[2]<3: _r[_name+'_error']='invalid shape '+str(_a.shape); continue
                if np.issubdtype(_a.dtype,np.floating): _a=np.clip(_a*(255 if _a.max()<=1 else 1),0,255)
                _a=np.ascontiguousarray(_a[:,:,:3],dtype=np.uint8); _r[_name+'_sha256']=_hash.sha256(_a.tobytes()).hexdigest()
                _h,_w=_a.shape[:2]; _roi=_a[_h//2-40:_h//2+40,_w//2-40:_w//2+40].astype(np.float32)
                _r[_name+'_center_rgb']=_roi.mean(axis=(0,1)).tolist()
                if _r['scheduled_capture']: _Image.fromarray(_a).save(_out/f'{_name}_{_k:03}.png')
        except Exception as _e: _r['error']=repr(_e)
        _rows.append(_r)
        if _k%12==0: _out.joinpath('samples.json').write_text(_json.dumps(_rows,default=str))
finally:
    _sub=None
    _out.joinpath('samples.json').write_text(_json.dumps(_rows,default=str))
    with _Usd.EditContext(stage,stage.GetSessionLayer()): stage.RemovePrim(_marker)
