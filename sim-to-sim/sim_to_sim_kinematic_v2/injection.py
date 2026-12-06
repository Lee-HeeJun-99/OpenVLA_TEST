import os as _os
from pathlib import Path as _Path
from isaacsim.core.utils.types import ArticulationAction as _Action
import omni.physx as _physx
_names = [f'joint_{i}' for i in range(1,7)] + ['gripper_joint_1','gripper_joint_2']
_ix = np.asarray([list(robot.dof_names).index(n) for n in _names], dtype=np.int64)
assert runtime.select_target_cube('red')
robot.set_joint_velocities(np.zeros(8),joint_indices=_ix)
_initial = np.asarray(robot.get_joint_positions(),dtype=float)[_ix].copy()
_initial_v = np.asarray(robot.get_joint_velocities(),dtype=float)[_ix].copy()
_cmd = _initial.copy()
_ticks=[]; _samples=[]
timeline.set_looping(False)
timeline.set_end_time(max(float(timeline.get_end_time()),float(timeline.get_current_time())+600.0))
_sub = _physx.get_physx_interface().subscribe_physics_step_events(lambda dt:_ticks.append(float(dt)))
_start=float(timeline.get_current_time())
_cubes={'red':'Cube_7cm','yellow':'YellowCube','blue':'BlueCube'}
def _objects():
    return {name: [np.asarray(x,dtype=float).tolist() for x in runtime.target_cubes[color].get_world_pose()] for color,name in _cubes.items()}
_initial_objects=_objects()
from pxr import Usd as _Usd, UsdGeom as _UG
_base_prim=stage.GetPrimAtPath('/World/a0509/base')
assert _base_prim.IsValid()
def _base_matrix():
    return np.asarray(_UG.XformCache(_Usd.TimeCode.Default()).GetLocalToWorldTransform(_base_prim)).T.tolist()
from PIL import Image as _Image
from fractions import Fraction as _Fraction
def _frame_stamp(value):
    if isinstance(value, dict):
        return _Fraction(int(value['referenceTimeNumerator']),int(value['referenceTimeDenominator']))
    if isinstance(value,(int,np.integer)):
        return _Fraction(int(value),1)
    raise TypeError(f'Unsupported camera frame stamp: {value!r}')
def _stamp_json(value):
    return {'numerator':value.numerator,'denominator':value.denominator}
_snapshots=[]
_image_dir=_Path(_os.environ['PAIR_IMAGES'])/'isaac'; _image_dir.mkdir(parents=True,exist_ok=True)
_paths={'base':'/World/a0509/base','tool0':'/World/a0509/link_6/tool0'}
_paths.update({n:'/World/a0509/link_6/tool0/'+n for n in ('left_Camera','right_Camera')})
_paths.update({n:'/World/Environment/Table/'+n for n in ('Top','LegFrontLeft','LegFrontRight','LegBackLeft','LegBackRight')})
def _state():
    cache=_UG.XformCache(_Usd.TimeCode.Default())
    matrices={n:np.asarray(cache.GetLocalToWorldTransform(stage.GetPrimAtPath(p))).T.tolist() for n,p in _paths.items()}
    return dict(qpos=np.asarray(robot.get_joint_positions(),dtype=float)[_ix].tolist(),objects=_objects(),matrices=matrices,time=float(timeline.get_current_time())-_start)
def _capture(phase):
    timeline.pause()
    before=len(_ticks); a=_state()
    previous={n:_frame_stamp(c.get_current_frame().get('rendering_frame')) for n,c in cameras.items()}
    for _ in range(4):
        rep.orchestrator.step(delta_time=0.0,rt_subframes=4,pause_timeline=True)
        simulation_app.update()
    b=_state()
    assert len(_ticks)==before, 'Physics advanced during snapshot'
    assert np.allclose(a['qpos'],b['qpos'],atol=1e-8,rtol=0), 'Joint changed during snapshot'
    assert abs(a['time']-b['time'])<1e-8, 'Timeline changed during snapshot'
    for n in a['objects']:
        for x,y in zip(a['objects'][n],b['objects'][n]): assert np.allclose(x,y,atol=1e-8,rtol=0), 'Object changed during snapshot'
    for n in a['matrices']: assert np.allclose(a['matrices'][n],b['matrices'][n],atol=1e-8,rtol=0), 'Transform changed during snapshot'
    b['phase']=phase; b['images']={}; b['frame_metadata']={}
    for key,n in [('primary','left_Camera'),('secondary','right_Camera')]:
        c=cameras[key]; f=c.get_current_frame(); frame=_frame_stamp(f.get('rendering_frame')); rgba=np.asarray(c.get_rgba())
        assert rgba.shape[:2]==(720,1280) and rgba.ndim==3 and rgba.shape[2]>=3, rgba.shape
        if np.issubdtype(rgba.dtype,np.floating): rgba=np.clip(rgba*(255 if rgba.max()<=1 else 1),0,255).astype(np.uint8)
        rgb=rgba[:,:,:3].astype(np.uint8); assert rgb.std()>1
        assert frame>previous[key], f'Stale rendering frame: {key}: {previous[key]} -> {frame}'
        name=phase+'_'+n+'.png'; _Image.fromarray(rgb).save(_image_dir/name); b['images'][n]=name
        b['frame_metadata'][n]=dict(before=_stamp_json(previous[key]),after=_stamp_json(frame),rendering_time=float(f['rendering_time']) if f.get('rendering_time') is not None else None)
    print('KINEMATIC_CAPTURE',phase,b['frame_metadata'],flush=True)
    _snapshots.append(b)
    _Path(_os.environ['RESPONSE_DIR'],'snapshots.json').write_text(json.dumps(dict(names=_names,snapshots=_snapshots),allow_nan=False))
    timeline.play()
def _step(cmd,phase):
    nonlocal _cmd
    _cmd=np.asarray(cmd,dtype=float).copy()
    assert np.isfinite(_cmd).all()
    robot.apply_action(_Action(joint_positions=_cmd,joint_indices=_ix))
    before=len(_ticks)
    simulation_app.update()
    if len(_ticks)!=before+1 or abs(_ticks[-1]-1/60)>1e-6: raise RuntimeError('Physics tick mismatch')
    t=float(timeline.get_current_time())-_start
    if abs(t-len(_ticks)/60)>0.002: raise RuntimeError('Timeline mismatch')
    _samples.append(dict(time=t,phase=phase,command=_cmd.tolist(),qpos=np.asarray(robot.get_joint_positions(),dtype=float)[_ix].tolist(),qvel=np.asarray(robot.get_joint_velocities(),dtype=float)[_ix].tolist(),objects=_objects(),base_matrix=_base_matrix()))
def _hold(n,phase):
    for _ in range(n): _step(_cmd,phase)
def _finger(goal,phase):
    start=_cmd.copy(); end=start.copy(); end[6:]=goal
    for k in range(180): _step(start+(end-start)*(k+1)/180,phase)
def _plan(target,phase,rrt=False):
    f=runtime.planner.plan_to_pose if rrt else runtime.planner.plan_linear_to_pose
    plan=f(target['position_m'],target['quaternion_wxyz'])
    assert len(plan.actions)>0
    for act in plan.actions:
        p=np.asarray(act.joint_positions,dtype=float).reshape(-1)
        assert p.size in (6,8),p.shape
        if act.joint_indices is not None:
            indices=np.asarray(act.joint_indices,dtype=int).reshape(-1)
            assert len(indices)==len(p)
            nxt=_cmd.copy()
            for j,v in zip(indices,p):
                loc=np.where(_ix==j)[0]
                if len(loc) and loc[0]<6: nxt[loc[0]]=v
        else:
            nxt=_cmd.copy(); nxt[:6]=p[:6]
        _step(nxt,phase)
    _hold(60,phase+'_hold')
_hold(60,'settle'); _capture('settle')
_finger([-0.029,0.029],'open'); _hold(60,'open_hold')
_targets=runtime.extract_cube_grasp_targets()
_threshold=max(0.05,float(runtime.lift_height_m)*0.5)
_plan(_targets['pregrasp'],'pregrasp',True); _capture('pregrasp')
_plan(_targets['grasp'],'approach'); _capture('approach')
_finger([0,0],'close'); _hold(60,'close_hold'); _capture('close')
_plan(_targets['lift'],'lift'); _hold(60,'final_hold'); _capture('lift')
_sub=None
_Path(_os.environ['RESPONSE_DIR'],'isaac_grasp.json').write_text(json.dumps(dict(names=_names,initial=_initial.tolist(),initial_velocity=_initial_v.tolist(),initial_objects=_initial_objects,physics_ticks=_ticks,samples=_samples,lift_threshold_m=_threshold),allow_nan=False))
