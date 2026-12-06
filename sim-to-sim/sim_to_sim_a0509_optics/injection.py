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
_hdr=None
try:
    import omni.replicator.core as _rep
    _rp=getattr(_cam,'_render_product_path',None) or _cam.get_render_product_path()
    _hdr=_rep.AnnotatorRegistry.get_annotator('HdrColor'); _hdr.attach([_rp])
except Exception as _err:
    _Path(_os.environ['OUT'],'hdr_attach_error.txt').write_text(repr(_err))

_names=[f'joint_{i}' for i in range(1,7)]+['gripper_joint_1','gripper_joint_2']
_ix=[list(robot.dof_names).index(n) for n in _names]
def _matrix(path):
    return _np.asarray(_Geom.XformCache().GetLocalToWorldTransform(stage.GetPrimAtPath(path))).T.tolist()
def _state():
    return dict(qpos=_np.asarray(robot.get_joint_positions())[_ix].tolist(),qvel=_np.asarray(robot.get_joint_velocities())[_ix].tolist(),objects={n:[_np.asarray(x).tolist() for x in runtime.target_cubes[c].get_world_pose()] for c,n in [('red','Cube_7cm'),('yellow','YellowCube'),('blue','BlueCube')]},camera_matrix=_matrix(_cam_path),base_matrix=_matrix('/World/a0509/base'))
_rows=[]; _last=None
for _i in range(36):
    _pre=_state(); simulation_app.update(); _post=_state(); _f=_cam.get_current_frame(); _stamp=str(_f.get('rendering_frame'))
    if _i>=12 and _stamp!=_last and _f.get('rgb') is not None:
        _a=_np.asarray(_f['rgb']); assert _a.shape[:2]==(720,1280)
        if _np.issubdtype(_a.dtype,_np.floating): _a=_np.clip(_a*(255 if _a.max()<=1 else 1),0,255)
        _k=len(_rows); _Image.fromarray(_a[:,:,:3].astype(_np.uint8)).save(_Path(_os.environ['OUT'],f'isaac_{_k}.png'))
        _rows.append(dict(pre=_pre,post=_post,stamp=_stamp,rendering_time=str(_f.get('rendering_time'))))
        if _hdr is not None:
            try:
                _raw=_hdr.get_data(); _raw=_raw['data'] if isinstance(_raw,dict) else _raw
                _ha=_np.asarray(_raw).copy()
                assert _ha.shape[:2]==(720,1280) and _ha.ndim==3 and _ha.shape[2]>=3 and _np.issubdtype(_ha.dtype,_np.floating) and _np.isfinite(_ha[:,:,:3]).all(),(_ha.shape,_ha.dtype)
                _np.savez_compressed(_Path(_os.environ['OUT'],f'isaac_{_k}_hdr.npz'),data=_ha)
            except Exception as _err:
                _Path(_os.environ['OUT'],f'hdr_{_k}_error.txt').write_text(repr(_err))

        if len(_rows)>=3: break
    _last=_stamp
_Path(_os.environ['OUT'],'paired_states.json').write_text(_json.dumps(dict(names=_names,rows=_rows),indent=2)); assert len(_rows)==3
