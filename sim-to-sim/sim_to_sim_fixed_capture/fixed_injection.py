import os as _os, json as _json, hashlib as _hash
from pathlib import Path as _Path
from pxr import Usd as _Usd, UsdGeom as _UG
from PIL import Image as _Image
import omni.physx as _px
_o=_Path(_os.environ['RESPONSE_DIR']); _requests=_json.loads((_o/'requested.json').read_text()); _results=[]
_names=[f'joint_{i}' for i in range(1,7)]+['gripper_joint_1','gripper_joint_2']
_ix=np.array([list(robot.dof_names).index(n) for n in _names],dtype=np.int64)
_cubes={'red':'Cube_7cm','yellow':'YellowCube','blue':'BlueCube'}
_map={str(getattr(c,'prim_path',getattr(c,'_prim_path',''))):c for c in cameras.values()}
_cp={n:'/World/a0509/link_6/tool0/'+n for n in ('left_Camera','right_Camera')}
assert all(p in _map for p in _cp.values()),list(_map)
_paths={}
for _n in ['base']+[f'link_{i}' for i in range(1,7)]+['tool1_1','tool1_2','tool0','Top','LegFrontLeft','LegFrontRight','LegBackLeft','LegBackRight']:
    _found=[str(p.GetPath()) for p in stage.Traverse() if p.GetName()==_n and (_n in ('Top','LegFrontLeft','LegFrontRight','LegBackLeft','LegBackRight') or str(p.GetPath()).startswith('/World/a0509/'))]
    assert len(_found)==1,(_n,_found); _paths[_n]=_found[0]
_paths.update(_cp)
def _matrix(p): return np.asarray(_UG.XformCache(_Usd.TimeCode.Default()).GetLocalToWorldTransform(stage.GetPrimAtPath(p))).T.tolist()
def _state():
    return dict(qpos=np.asarray(robot.get_joint_positions())[_ix].tolist(),qvel=np.asarray(robot.get_joint_velocities())[_ix].tolist(),objects={n:[np.asarray(x).tolist() for x in runtime.target_cubes[c].get_world_pose()] for c,n in _cubes.items()},matrices={n:_matrix(p) for n,p in _paths.items()})
_ticks=[]; _sub=_px.get_physx_interface().subscribe_physics_step_events(lambda dt:_ticks.append(float(dt)))
timeline.pause(); _t=float(timeline.get_current_time()); _initial=_state()
try:
    for _req in _requests:
        _s=_req['state']; _dir=_o/'fresh'/(_req['task']+'_'+_req['phase']); _dir.mkdir(parents=True)
        robot.set_joint_positions(np.asarray(_s['qpos']),joint_indices=_ix); robot.set_joint_velocities(np.zeros(8),joint_indices=_ix)
        for _c,_n in _cubes.items():
            _p,_q=_s['objects'][_n]; runtime.target_cubes[_c].set_world_pose(position=np.asarray(_p),orientation=np.asarray(_q))
        _pre=_state(); _start=len(_ticks); _old={n:str(_map[p].get_current_frame().get('rendering_frame')) for n,p in _cp.items()}
        for _i in range(24): simulation_app.update()
        _post=_state(); assert len(_ticks)==0 and float(timeline.get_current_time())==_t,('Unexpected physics advancement',len(_ticks))
        assert np.max(np.abs(np.asarray(_post['qpos'])-np.asarray(_s['qpos'])))<=1e-5, 'Requested joint state not applied'
        assert np.max(np.abs(np.asarray(_pre['qpos'])-np.asarray(_post['qpos'])))<=1e-7, 'Joint state changed'
        for _n,(_p,_q) in _s['objects'].items():
            _pp,_qq=_post['objects'][_n]; assert np.linalg.norm(np.asarray(_pp)-_p)<=1e-5 and abs(np.dot(_qq,_q))>=1-1e-5,('Object pose mismatch',_n)
        _rec=dict(task=_req['task'],phase=_req['phase'],state=_post,physics_ticks=0,views={},archived_stable=_req['archived_stable'])
        for _n,_p in _cp.items():
            _cam=_map[_p]; _f=_cam.get_current_frame(); _stamp=str(_f.get('rendering_frame')); assert _stamp not in ('None',_old[_n]),('No fresh paused camera frame',_n,_stamp)
            _a=np.asarray(_f['rgb']); assert _a.dtype==np.uint8 and _a.shape[:2]==(720,1280) and _a.shape[2]>=3
            _a=np.ascontiguousarray(_a[:,:,:3]); _fn=_dir/(_n+'.png'); _Image.fromarray(_a).save(_fn)
            _pr=stage.GetPrimAtPath(_p); _uc=_UG.Camera(_pr)
            _rec['views'][_n]=dict(image=str(_fn.relative_to(_o)),sha256=_hash.sha256(_a.tobytes()).hexdigest(),K=np.asarray(_cam.get_intrinsics_matrix()).tolist(),rendering_frame=_stamp,clipping_range=list(_uc.GetClippingRangeAttr().Get()),depth_available=False)
        _results.append(_rec); (_o/'fresh_capture.json').write_text(_json.dumps(_results,indent=2,allow_nan=False)); print('FIXED',_req['task'],_req['phase'],flush=True)
finally:
    _sub=None
    # No USD save. This process is disposable; leave timeline paused.
assert len(_results)==9
