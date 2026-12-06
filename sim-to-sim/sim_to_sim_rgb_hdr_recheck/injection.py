import os as _os,json as _json
from pathlib import Path as _Path
from pxr import UsdLux as _Lux, UsdGeom as _Geom, Sdf as _Sdf
import carb as _carb

def _val(v):
    if v is None or isinstance(v,(str,int,float,bool)): return v
    if isinstance(v,_Sdf.AssetPath): return {'path':v.path,'resolved':v.resolvedPath}
    try: return [_val(x) for x in v]
    except TypeError: return str(v)
_r={'lights':[], 'cameras':[], 'settings':{}}
for _p in stage.Traverse():
    if not (_p.HasAPI(_Lux.LightAPI) or _p.IsA(_Geom.Camera)): continue
    _row={'path':str(_p.GetPath()),'type':str(_p.GetTypeName()),'schemas':list(_p.GetAppliedSchemas()),'attrs':{}}
    for _a in _p.GetAttributes():
        try: _row['attrs'][_a.GetName()]={'value':_val(_a.Get()),'authored':_a.HasAuthoredValueOpinion()}
        except Exception as _e: _row['attrs'][_a.GetName()]={'error':str(_e)}
    _r['lights' if _p.HasAPI(_Lux.LightAPI) else 'cameras'].append(_row)
_s=_carb.settings.get_settings()
for _k in ['/rtx/lighting/defaultUsdLuxVersion','/rtx/post/tonemap/op','/rtx/post/tonemap/exposure','/rtx/post/tonemap/filmIso','/rtx/post/tonemap/cameraShutter','/rtx/post/tonemap/fNumber','/rtx/post/histogram/enabled','/rtx/post/autoExposure/enabled','/rtx/rendermode','/rtx/post/tonemap']:
    try: _r['settings'][_k]=_val(_s.get(_k))
    except Exception as _e: _r['settings'][_k]={'error':str(_e)}
_Path(_os.environ['OUT'],'isaac_lighting.json').write_text(_json.dumps(_r,indent=2))
from PIL import Image as _Image
import numpy as _np
_cam_path='/World/a0509/link_6/tool0/left_Camera'
_matches=[c for c in cameras.values() if str(getattr(c,'prim_path',getattr(c,'_prim_path','')))==_cam_path]
assert len(_matches)==1
_cam=_matches[0]
_names=[f'joint_{i}' for i in range(1,7)]+['gripper_joint_1','gripper_joint_2']
_ix=[list(robot.dof_names).index(n) for n in _names]
def _matrix(path):
    return _np.asarray(_Geom.XformCache().GetLocalToWorldTransform(stage.GetPrimAtPath(path))).T.tolist()
def _state():
    return dict(qpos=_np.asarray(robot.get_joint_positions())[_ix].tolist(),qvel=_np.asarray(robot.get_joint_velocities())[_ix].tolist(),objects={n:[_np.asarray(x).tolist() for x in runtime.target_cubes[c].get_world_pose()] for c,n in [('red','Cube_7cm'),('yellow','YellowCube'),('blue','BlueCube')]},camera_matrix=_matrix(_cam_path),base_matrix=_matrix('/World/a0509/base'))

# Same original camera path, no changes to camera, lights or timeline.
import hashlib as _hashlib
import traceback as _traceback
_mode=_os.environ['RGB_CASE']
_out=_Path(_os.environ['OUT'])
_rp=str(getattr(_cam,'_render_product_path',None) or _cam.get_render_product_path())
assert _rp.startswith('/'), _rp
_events=[]; _rows=[]; _hdr=None; _separate=None; _target=None
_keys=['op','filmIso','cameraShutter','fNumber','enableSrgbToGamma','colorMode','dither','cm2Factor','exposureTime','exposureKey','whiteScale','maxWhiteLuminance','whitepoint']
def _settings():
    return {k:_val(_s.get('/rtx/post/tonemap/'+k)) for k in _keys} | {'histogram':_val(_s.get('/rtx/post/histogram/enabled')),'render_mode':_val(_s.get('/rtx/rendermode'))}
def _event(name,**kw):
    _events.append(dict(event=name,settings=_settings(),original_render_product=_rp,**kw)); (_out/'events.json').write_text(_json.dumps(_events,indent=2))
def _attach(separate=False):
    nonlocal _hdr,_separate,_target
    import omni.replicator.core as _rep
    _target=_rp
    if separate:
        _separate=_rep.create.render_product(_cam_path,(1280,720),name='S2S_HDR_Only',force_new=True)
        _target=str(_separate.path)
        assert _target.startswith('/') and _target!=_rp, (_rp,_target)
    _hdr=_rep.AnnotatorRegistry.get_annotator('HdrColor')
    _hdr.attach([_target]); _event('attach',target=_target,separate=separate)
def _detach():
    nonlocal _hdr,_separate
    if _hdr is not None:
        _hdr.detach([_target]); _hdr=None
    if _separate is not None:
        _separate.destroy(); _separate=None
    _event('detach',target=_target)
_event('start',mode=_mode)
try:
    if _mode=='same_early': _attach()
    if _mode in ('separate_early','separate_b'): _attach(True)
    _last=None
    for _phase in range(3):
        if _mode=='cycle' and _phase==1: _attach()
        if _mode=='cycle' and _phase==2: _detach()
        _event('phase_start',phase=_phase)
        _saved=0
        for _i in range(36):
            _pre=_state(); simulation_app.update(); _post=_state()
            _f=_cam.get_current_frame(); _stamp=str(_f.get('rendering_frame'))
            if _i>=12 and _stamp!=_last and _f.get('rgb') is not None and _saved<3:
                _a=_np.asarray(_f['rgb']).copy(); assert _a.shape[:2]==(720,1280) and _a.ndim==3 and _a.shape[2]>=3 and _np.isfinite(_a).all(),(_a.shape,_a.dtype)
                _raw=_a[:,:,:3]; _scale=255 if _np.issubdtype(_a.dtype,_np.floating) and _a.max()<=1 else 1
                _rgb=_np.clip(_raw*_scale if _scale!=1 else _raw,0,255).astype(_np.uint8)
                _tag=f'p{_phase}_f{_saved}'
                _Image.fromarray(_rgb).save(_out/(_tag+'.png'))
                _np.savez_compressed(_out/(_tag+'_rgb.npz'),data=_a)
                _row=dict(phase=_phase,update=_i,tag=_tag,pre=_pre,post=_post,stamp=_stamp,rendering_time=str(_f.get('rendering_time')),dtype=str(_a.dtype),shape=list(_a.shape),raw_min=float(_a.min()),raw_max=float(_a.max()),scale=_scale,luma=float((_rgb.astype(float)@_np.array([.2126,.7152,.0722])).mean()),settings=_settings(),rgb_sha256=_hashlib.sha256(_rgb.tobytes()).hexdigest())
                if _hdr is not None:
                    try:
                        _h=_hdr.get_data(); _h=_h['data'] if isinstance(_h,dict) else _h; _h=_np.asarray(_h).copy()
                        assert _h.shape[:2]==(720,1280) and _h.ndim==3 and _h.shape[2]>=3 and _np.issubdtype(_h.dtype,_np.floating) and _np.isfinite(_h[:,:,:3]).all(),(_h.shape,_h.dtype)
                        _np.savez_compressed(_out/(_tag+'_hdr.npz'),data=_h); _row['hdr']=dict(dtype=str(_h.dtype),max=float(_h[:,:,:3].max()),mean=float(_h[:,:,:3].mean()))
                    except Exception as _e: _row['hdr_error']=repr(_e)
                _rows.append(_row); (_out/'frames.json').write_text(_json.dumps(_rows,indent=2)); _saved+=1
            _last=_stamp
        assert _saved==3, (_mode,_phase,_saved)
    _event('complete')
except Exception:
    (_out/'capture_error.txt').write_text(_traceback.format_exc()); raise
finally:
    if _hdr is not None or _separate is not None:
        try: _detach()
        except Exception: (_out/'cleanup_error.txt').write_text(_traceback.format_exc())
