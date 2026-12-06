import os as _os, json as _json, hashlib as _hash, time as _wall
from pathlib import Path as _Path
from pxr import Usd as _Usd, UsdGeom as _UG, Gf as _Gf
from PIL import Image as _Image
from isaacsim.core.utils.types import ArticulationAction as _Action
import omni.physx as _px
_out=_Path(_os.environ['RESPONSE_DIR']); (_out/'isaac_rgb').mkdir(exist_ok=True)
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
    _sphere=_UG.Sphere.Define(stage,_marker); _sphere.CreateRadiusAttr(.0032); _sphere.CreateDisplayColorAttr([_Gf.Vec3f(1.,0.,1.)]); _op=_UG.Xformable(_sphere).AddTranslateOp()

_q0=np.asarray(robot.get_joint_positions(),dtype=float)[_ix].copy()
_K=np.asarray(_cam.get_intrinsics_matrix(),dtype=float); assert _K.shape==(3,3) and np.isfinite(_K).all()
_depth=.10
assert float(_cam.get_clipping_range()[0]) < _depth-.0032
_grid=np.array([(u,v) for v in (100,230,360,490,620) for u in (100,220,1060,1180)],float)
_rng=np.random.default_rng(20261206); _recent=[]
def _coded_point():
    options=[i for i,g in enumerate(_grid) if i not in _recent[-12:] and (not _recent or np.linalg.norm(g-_grid[_recent[-1]])>=120)]
    i=int(_rng.choice(options)); _recent.append(i); u,v=_grid[i]; local=np.array([(u-_K[0,2])*_depth/_K[0,0],-(v-_K[1,2])*_depth/_K[1,1],-_depth,1.]); return (np.asarray(_matrix(_path))@local)[:3],i
_point,_code=_coded_point()
with _Usd.EditContext(stage,stage.GetSessionLayer()): _op.Set(_Gf.Vec3d(*map(float,_point)))
_rows=[]; _history=[]; _origin=None; _last_stamp=None; _render_origin=None
_out.joinpath('isaac_config.json').write_text(_json.dumps(dict(names=_names,path=_path,frequency=10,K=_K.tolist(),marker_world_initial=_point.tolist(),marker_mode='camera_relative_coded_position_every_physics_tick',marker_grid=_grid.tolist(),marker_depth=_depth,marker_seed=20261206,q0=_q0.tolist(),marker_radius=.0032,amplitude_deg=4,period_s=4,controller_modified=False),indent=2))
try:
    # Fixed, predeclared grid. No failed positions are removed from the test.
    _preflight=[]; (_out/'preflight_rgb').mkdir(exist_ok=True)
    for _i,(_u,_v) in enumerate(_grid):
        for _j in range(18):
            robot.apply_action(_Action(joint_positions=_q0,joint_indices=_ix))
            _local=np.array([(_u-_K[0,2])*_depth/_K[0,0],-(_v-_K[1,2])*_depth/_K[1,1],-_depth,1.])
            _p=(np.asarray(_matrix(_path))@_local)[:3]
            with _Usd.EditContext(stage,stage.GetSessionLayer()): _op.Set(_Gf.Vec3d(*map(float,_p)))
            _n=len(_ticks); simulation_app.update(); assert len(_ticks)==_n+1 and abs(_ticks[-1]-1/60)<1e-6
        _f=_cam.get_current_frame(); _a=np.asarray(_f.get('rgb')); assert _a.dtype==np.uint8 and _a.ndim==3 and _a.shape[:2]==(720,1280) and _a.shape[2]>=3
        _a=np.ascontiguousarray(_a[:,:,:3]); _file=f'preflight_rgb/{_i:02d}.png'; _Image.fromarray(_a).save(_out/_file)
        _preflight.append(dict(marker_code=_i,image=_file,sha256=_hash.sha256(_a.tobytes()).hexdigest(),state=_state(),marker_world=_p.tolist(),tick=len(_ticks),stamp=str(_f.get('rendering_frame'))))
    _out.joinpath('preflight.json').write_text(_json.dumps(_preflight,allow_nan=False))
    for _k in range(660):
        _cmd=_q0.copy(); _cmd[0]+=np.deg2rad(4)*np.sin(2*np.pi*max(0,_k-36)/240)
        robot.apply_action(_Action(joint_positions=_cmd,joint_indices=_ix))
        _point,_code=_coded_point()
        with _Usd.EditContext(stage,stage.GetSessionLayer()): _op.Set(_Gf.Vec3d(*map(float,_point)))
        _pre=_state(); _n=len(_ticks); simulation_app.update(); _after=float(timeline.get_current_time())
        assert len(_ticks)==_n+1 and abs(_ticks[-1]-1/60)<1e-6
        _s=_state(); _history.append(dict(tick=len(_ticks),timeline=_after,state=_s,pre_state=_pre,marker_world=_point.tolist(),marker_code=_code,command=_cmd.tolist()))
        _f=_cam.get_current_frame(); _stamp=str(_f.get('rendering_frame')); _rt=float(_f['rendering_time']) if _f.get('rendering_time') is not None else None
        _new=_last_stamp is not None and _stamp!=_last_stamp; _last_stamp=_stamp
        if _origin is None and _k>=36 and _new and _rt is not None: _origin=len(_ticks); _origin_time=_after; _render_origin=_rt
        if _origin is not None and (len(_ticks)-_origin)%6==0 and len(_rows)<100:
            _a=np.asarray(_f.get('rgb')); assert _a.ndim==3 and _a.shape[:2]==(720,1280) and _a.shape[2]>=3,_a.shape
            assert _a.dtype==np.uint8,('Unexpected original RGB dtype',_a.dtype)
            _a=np.ascontiguousarray(_a[:,:,:3],dtype=np.uint8); _fid=len(_rows); _file=f'isaac_rgb/{_fid:03d}.png'; _Image.fromarray(_a).save(_out/_file)
            _rows.append(dict(frame_id=_fid,time=_after-_origin_time,target_time=_fid/10,tick=len(_ticks),timeline=_after,rendering_elapsed=_rt-_render_origin if _rt is not None else None,fresh_metadata=_new,stamp=_stamp,sha256=_hash.sha256(_a.tobytes()).hexdigest(),image=_file,state=_s,pre_state=_pre,marker_world=_point.tolist(),marker_code=_code,command=_cmd.tolist()))
            if _fid%10==0: print('moving frame',_fid,flush=True)
        if len(_rows)==100 and len(_ticks)>=_origin+600: break
finally:
    _sub=None
    _out.joinpath('isaac_frames.json').write_text(_json.dumps(_rows,allow_nan=False)); _out.joinpath('isaac_history.json').write_text(_json.dumps(_history,allow_nan=False))
    with _Usd.EditContext(stage,stage.GetSessionLayer()): stage.RemovePrim(_marker)
assert len(_rows)==100
