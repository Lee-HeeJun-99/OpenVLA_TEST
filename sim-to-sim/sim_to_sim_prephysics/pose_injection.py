import os as _os
from pathlib import Path as _Path
from isaacsim.core.utils.types import ArticulationAction as _Action
import omni.physx as _physx
_names = [f'joint_{i}' for i in range(1,7)] + ['gripper_joint_1','gripper_joint_2']
_ix = np.asarray([list(robot.dof_names).index(n) for n in _names], dtype=np.int64)
_task = _os.environ.get('POSE_TASK','red')
assert _task in ('red','yellow','blue')
assert runtime.select_target_cube(_task)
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
import hashlib as _hashlib
import omni.replicator.core as _rep
import carb as _carb
_out=_Path(_os.environ['OUT'])
_left=cameras['primary']; _right=cameras['secondary']
_left_path=str(getattr(_left,'prim_path',getattr(_left,'_prim_path','')))
assert _left_path=='/World/a0509/link_6/tool0/left_Camera',_left_path
assert str(getattr(_right,'prim_path',getattr(_right,'_prim_path','')))=='/World/a0509/link_6/tool0/right_Camera'
_original_rp={k:str(getattr(c,'_render_product_path',None) or c.get_render_product_path()) for k,c in cameras.items()}
_hdr_enabled=_os.environ.get('POSE_HDR','1')=='1'
_hdr=None; _rp=None; _hdr_path=None
if _hdr_enabled:
    _rp=_rep.create.render_product(_left_path,(1280,720),name='S2S_HDR_Only',force_new=True)
    _hdr_path=str(_rp.path); assert _hdr_path.startswith('/') and _hdr_path not in _original_rp.values()
    _hdr=_rep.AnnotatorRegistry.get_annotator('HdrColor'); _hdr.attach([_hdr_path])
_settings=_carb.settings.get_settings()
_pose_info=dict(task=_task,hdr_enabled=_hdr_enabled,original_render_products=_original_rp,hdr_render_product=_hdr_path,cameras={k:dict(K=np.asarray(c.get_intrinsics_matrix()).tolist(),frequency=float(c.get_frequency()),resolution=list(c.get_resolution()),clipping=list(c.get_clipping_range())) for k,c in cameras.items()},rtx={k:_settings.get(k) for k in ['/rtx/post/tonemap/op','/rtx/post/tonemap/filmIso','/rtx/post/tonemap/cameraShutter','/rtx/post/tonemap/fNumber','/rtx/post/tonemap/enableSrgbToGamma','/rtx/post/histogram/enabled','/rtx/rendermode','/app/hydraEngine/waitIdle']})
(_out/'pose_config.json').write_text(json.dumps(_pose_info,indent=2,default=str))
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
_paths.update({n:'/World/a0509/'+n for n in [f'link_{i}' for i in range(1,7)]+['tool1_1','tool1_2']})
_paths.update({n:'/World/a0509/link_6/tool0/'+n for n in ('left_Camera','right_Camera')})
_paths.update({n:'/World/Environment/Table/'+n for n in ('Top','LegFrontLeft','LegFrontRight','LegBackLeft','LegBackRight')})
def _state():
    cache=_UG.XformCache(_Usd.TimeCode.Default())
    matrices={n:np.asarray(cache.GetLocalToWorldTransform(stage.GetPrimAtPath(p))).T.tolist() for n,p in _paths.items()}
    return dict(qpos=np.asarray(robot.get_joint_positions(),dtype=float)[_ix].tolist(),qvel=np.asarray(robot.get_joint_velocities(),dtype=float)[_ix].tolist(),objects=_objects(),matrices=matrices,time=float(timeline.get_current_time())-_start,tick=len(_ticks))
def _capture(phase):
    # Keep timeline playing. Only ordinary 60 Hz physics updates are used.
    previous={n:_frame_stamp(c.get_current_frame().get('rendering_frame')) for n,c in cameras.items()}
    history=[]
    for k in range(60):
        _step(_cmd,phase+'_capture_hold')
        state=_state()
        stamps={n:_frame_stamp(c.get_current_frame().get('rendering_frame')) for n,c in cameras.items()}
        history.append((state,stamps))
        # At least 0.5 s settling; both camera timestamps must advance recently.
        if k<29: continue
        window=history[-12:]
        if not all(stamps[n]>window[0][1][n] and stamps[n]>previous[n] for n in cameras): continue
        q=np.asarray([x[0]['qpos'] for x in window]); drift=np.ptp(q,axis=0)
        object_drift={n:max(float(np.linalg.norm(np.asarray(x[0]['objects'][n][0])-state['objects'][n][0])) for x in window) for n in state['objects']}
        object_rot={n:max(float(2*np.degrees(np.arccos(np.clip(abs(np.dot(np.asarray(x[0]['objects'][n][1]),state['objects'][n][1])/(np.linalg.norm(x[0]['objects'][n][1])*np.linalg.norm(state['objects'][n][1]))),0,1)))) for x in window) for n in state['objects']}
        matrix_pos={n:max(float(np.linalg.norm(np.asarray(x[0]['matrices'][n])[:3,3]-np.asarray(state['matrices'][n])[:3,3])) for x in window) for n in state['matrices']}
        matrix_rot={}
        for n in state['matrices']:
            R=np.asarray(state['matrices'][n])[:3,:3]; R=R/np.linalg.norm(R,axis=0)
            angles=[]
            for x in window:
                A=np.asarray(x[0]['matrices'][n])[:3,:3]; A=A/np.linalg.norm(A,axis=0)
                angles.append(float(np.degrees(np.arccos(np.clip((np.trace(R.T@A)-1)/2,-1,1)))))
            matrix_rot[n]=max(angles)
        stable=bool(np.max(drift[:6])<=np.deg2rad(.01) and np.max(drift[6:])<=.0001 and max(object_drift.values())<=.0001 and max(object_rot.values())<=.01 and max(matrix_pos.values())<=.0001 and max(matrix_rot.values())<=.01)
        if not stable and k<59: continue
        b=state; b['phase']=phase; b['images']={}; b['frame_metadata']={}
        b['capture_quality']=dict(stable_window_pass=stable,window_s=window[-1][0]['time']-window[0][0]['time'],arm_range_deg=float(np.degrees(np.max(drift[:6]))),finger_range_mm=float(np.max(drift[6:])*1000),object_position_mm={n:v*1000 for n,v in object_drift.items()},object_rotation_deg=object_rot,matrix_position_mm={n:v*1000 for n,v in matrix_pos.items()},matrix_rotation_deg=matrix_rot,exact_render_state_sync_verified=False)
        for key,n in [('primary','left_Camera'),('secondary','right_Camera')]:
            c=cameras[key]; f=c.get_current_frame(); frame=_frame_stamp(f.get('rendering_frame')); rgba=np.asarray(f.get('rgb')).copy()
            assert rgba.shape[:2]==(720,1280) and rgba.ndim==3 and rgba.shape[2]>=3, rgba.shape
            assert rgba.dtype==np.uint8,('Unexpected original RGB dtype',rgba.dtype)
            rgb=rgba[:,:,:3].astype(np.uint8); assert rgb.std()>1
            assert frame==stamps[key] and frame>previous[key], f'Unexpected rendering stamp: {key}: {frame}'
            name=phase+'_'+n+'.png'; _Image.fromarray(rgb).save(_image_dir/name); b['images'][n]=name
            b['frame_metadata'][n]=dict(before=_stamp_json(previous[key]),after=_stamp_json(frame),rendering_time=float(f['rendering_time']) if f.get('rendering_time') is not None else None,dtype=str(rgba.dtype),rgb_sha256=_hashlib.sha256(np.ascontiguousarray(rgb).tobytes()).hexdigest(),render_product=_original_rp[key])
        b['hdr']=None
        if _hdr_enabled:
            try:
                _h=_hdr.get_data(); _h=_h['data'] if isinstance(_h,dict) else _h; _h=np.asarray(_h).copy()
                assert _h.shape==(720,1280,4) and np.issubdtype(_h.dtype,np.floating) and np.isfinite(_h[:,:,:3]).all() and _h[:,:,:3].max()>0,(_h.shape,_h.dtype)
                _hn=phase+'_left_hdr.npz'; np.savez_compressed(_image_dir/_hn,data=_h)
                b['hdr']=dict(path=_hn,shape=list(_h.shape),dtype=str(_h.dtype),maximum=float(_h[:,:,:3].max()),render_product=_hdr_path,exact_timestamp_match=False)
            except Exception as _e: b['hdr_error']=repr(_e)
        b['state_after_capture']=_state()
        print('KINEMATIC_CAPTURE',phase,b['capture_quality'],b['frame_metadata'],flush=True)
        _snapshots.append(b)
        _Path(_os.environ['RESPONSE_DIR'],'snapshots.json').write_text(json.dumps(dict(names=_names,snapshots=_snapshots),allow_nan=False))
        return
    raise RuntimeError(f'No fresh stereo frames during ordinary simulation updates: {phase}; before={previous}, last={stamps}')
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
try:
    _hold(60,'settle'); _capture('settle')
    _finger([-0.029,0.029],'open'); _hold(60,'open_hold')
    _targets=runtime.extract_cube_grasp_targets()
    _threshold=max(0.05,float(runtime.lift_height_m)*0.5)
    _plan(_targets['pregrasp'],'pregrasp',True); _capture('pregrasp')
    _plan(_targets['grasp'],'approach'); _capture('approach')
    _finger([0,0],'close'); _hold(60,'close_hold'); _capture('close')
    _plan(_targets['lift'],'lift'); _hold(60,'final_hold'); _capture('lift')
finally:
    _sub=None
    (_out/'isaac_grasp.json').write_text(json.dumps(dict(names=_names,initial=_initial.tolist(),initial_velocity=_initial_v.tolist(),initial_objects=_initial_objects,physics_ticks=_ticks,samples=_samples),allow_nan=False))
    if _hdr is not None: _hdr.detach([_hdr_path])
    if _rp is not None: _rp.destroy()
