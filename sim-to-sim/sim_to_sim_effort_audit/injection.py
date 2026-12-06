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
_effort_errors={}
def _optional(name,fn):
    if name in _effort_errors: return None
    try:
        a=np.asarray(fn(),dtype=float)
        if not np.isfinite(a).all(): raise ValueError('nonfinite')
        return a.tolist()
    except Exception as e:
        _effort_errors[name]=repr(e); return None
def _efforts():
    return dict(measured=_optional('measured',lambda:robot.get_measured_joint_efforts(joint_indices=_ix)),explicit=_optional('explicit',lambda:robot.get_applied_joint_efforts(joint_indices=_ix)),reaction=_optional('reaction',lambda:robot.get_measured_joint_forces(joint_indices=_ix)),tensor_dof_effort=_optional('tensor_dof_effort',lambda:np.asarray(robot._articulation_view._physics_view.get_dof_actuation_forces())[0,_ix]))
_initial_base_matrix=_base_matrix()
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
    _samples.append(dict(time=t,phase=phase,command=_cmd.tolist(),qpos=np.asarray(robot.get_joint_positions(),dtype=float)[_ix].tolist(),qvel=np.asarray(robot.get_joint_velocities(),dtype=float)[_ix].tolist(),objects=_objects(),base_matrix=_base_matrix(),efforts=_efforts()))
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
_hold(60,'settle')
_finger([-0.029,0.029],'open'); _hold(60,'open_hold')
_targets=runtime.extract_cube_grasp_targets()
_threshold=max(0.05,float(runtime.lift_height_m)*0.5)
_plan(_targets['pregrasp'],'pregrasp',True)
_plan(_targets['grasp'],'approach')
_finger([0,0],'close'); _hold(60,'close_hold')
_plan(_targets['lift'],'lift'); _hold(60,'final_hold')
_sub=None
_Path(_os.environ['RESPONSE_DIR'],'isaac_grasp.json').write_text(json.dumps(dict(names=_names,initial=_initial.tolist(),initial_velocity=_initial_v.tolist(),initial_objects=_initial_objects,physics_ticks=_ticks,samples=_samples,lift_threshold_m=_threshold,effort_errors=_effort_errors,initial_base_matrix=_initial_base_matrix),allow_nan=False))
