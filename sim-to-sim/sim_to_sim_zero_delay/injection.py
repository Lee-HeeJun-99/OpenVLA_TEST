import os as _os, json as _json, hashlib as _hash, time as _wall
from pathlib import Path as _Path
from pxr import Usd as _Usd, UsdGeom as _UG, Gf as _Gf
from PIL import Image as _Image
import omni.physx as _px
import carb as _carb
_settings=_carb.settings.get_settings()
_keys=['/app/hydraEngine/waitIdle','/app/updateOrder/checkForHydraRenderComplete','/exts/isaacsim.ros2.bridge/publish_multithreading_disabled']
_out=_Path(_os.environ['RESPONSE_DIR']); _out.joinpath('runtime_settings.json').write_text(_json.dumps({k:_settings.get(k) for k in _keys},indent=2)); (_out/'isaac_rgb').mkdir(exist_ok=True)
_path='/World/a0509/link_6/tool0/left_Camera'
_prim=stage.GetPrimAtPath(_path)
_mapping={str(k):str(getattr(c,'prim_path',getattr(c,'_prim_path',''))) for k,c in cameras.items()}
_matches=[k for k,v in _mapping.items() if v==_path]; assert len(_matches)==1,_mapping
_cam=cameras[_matches[0]]; assert abs(float(_cam.get_frequency())-10)<1e-6
_names=[f'joint_{i}' for i in range(1,7)]+['gripper_joint_1','gripper_joint_2']
_ix=np.array([list(robot.dof_names).index(n) for n in _names],dtype=np.int64)
_cubes={'red':'Cube_7cm','yellow':'YellowCube','blue':'BlueCube'}
def _matrix(path):
    p=stage.GetPrimAtPath(path); assert p.IsValid(),path
    return np.asarray(_UG.XformCache(_Usd.TimeCode.Default()).GetLocalToWorldTransform(p)).T.tolist()
def _state():
    return dict(qpos=np.asarray(robot.get_joint_positions())[_ix].tolist(),qvel=np.asarray(robot.get_joint_velocities())[_ix].tolist(),objects={n:[np.asarray(x).tolist() for x in runtime.target_cubes[c].get_world_pose()] for c,n in _cubes.items()},camera_matrix=_matrix(_path),ee_matrix=_matrix('/World/a0509/link_6/tool0'),base_matrix=_matrix('/World/a0509/base'))
_ticks=[]; _sub=_px.get_physx_interface().subscribe_physics_step_events(lambda dt:_ticks.append(float(dt)))
timeline.set_looping(False); timeline.set_end_time(max(float(timeline.get_end_time()),float(timeline.get_current_time())+90.))
_marker='/World/SensorAlignmentDiagnosticMarker'; assert not stage.GetPrimAtPath(_marker).IsValid()
with _Usd.EditContext(stage,stage.GetSessionLayer()):
    _sphere=_UG.Sphere.Define(stage,_marker); _sphere.CreateRadiusAttr(.035); _sphere.CreateDisplayColorAttr([_Gf.Vec3f(1.,0.,1.)]); _op=_UG.Xformable(_sphere).AddTranslateOp()
# Nonperiodic binary sequence, changed at every physics tick.
import random as _random
_rng=_random.Random(20261204); _sequence=[_rng.randrange(2) for _ in range(720)]
_rows=[]; _last_stamp=None; _last_hash=None
try:
    for _k,_phase in enumerate(_sequence):
        _mat=_UG.XformCache(_Usd.TimeCode.Default()).GetLocalToWorldTransform(_prim)
        with _Usd.EditContext(stage,stage.GetSessionLayer()): _op.Set(_mat.Transform(_Gf.Vec3d(.09 if _phase else 0.,0.,-.30)))
        _before=float(timeline.get_current_time()); _pre=_state(); _n=len(_ticks)
        simulation_app.update(); _after=float(timeline.get_current_time())
        assert len(_ticks)==_n+1 and abs(_ticks[-1]-1/60)<1e-6
        _f=_cam.get_current_frame(); _stamp=str(_f.get('rendering_frame')); _rt=_f.get('rendering_time'); _new=_last_stamp is not None and _stamp!=_last_stamp
        _a=np.asarray(_f.get('rgb')); _valid=_a.ndim==3 and _a.shape[:2]==(720,1280) and _a.shape[2]>=3
        _mag=None; _sha=None
        if _valid:
            if np.issubdtype(_a.dtype,np.floating): _a=np.clip(_a*(255 if _a.max()<=1 else 1),0,255)
            _a=np.ascontiguousarray(_a[:,:,:3],dtype=np.uint8); _sha=_hash.sha256(_a.tobytes()).hexdigest(); _roi=_a[320:400,600:680].astype(float); _mag=float(np.mean((_roi[:,:,0]-_roi[:,:,1]>45)&(_roi[:,:,2]-_roi[:,:,1]>45)))
        _rows.append(dict(tick=len(_ticks),phase=_phase,pre_timeline=_before,timeline=_after,stamp=_stamp,rendering_time=float(_rt) if _rt is not None else None,new_metadata=_new,sha256=_sha,new_rgb=_sha is not None and _last_hash is not None and _sha!=_last_hash,magenta=_mag,pre_state=_pre,state=_state()))
        _last_stamp=_stamp; _last_hash=_sha
        if _k%60==0: _out.joinpath('latency_rows.json').write_text(_json.dumps(_rows,allow_nan=False)); print('latency tick',_k,flush=True)
finally:
    _sub=None; _out.joinpath('latency_rows.json').write_text(_json.dumps(_rows,allow_nan=False))
    with _Usd.EditContext(stage,stage.GetSessionLayer()): stage.RemovePrim(_marker)
assert len(_rows)==720
