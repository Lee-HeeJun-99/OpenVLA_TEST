import os as _os, json as _json
from pathlib import Path as _Path
import numpy as _np
_root=_Path(_os.environ['RESPONSE_DIR'])
_body=_Path(_os.environ['PACKAGE'])/'episode_body.py'
_count=int(_os.environ.get('S2S_EPISODES','10'))
assert 1<=_count<=10
# Snapshot all articulation DOFs, not just the eight diagnostic command joints.
_objects=dict(runtime.target_cubes)
def _snapshot():
    return dict(qpos=_np.asarray(robot.get_joint_positions(),dtype=float).copy(),qvel=_np.asarray(robot.get_joint_velocities(),dtype=float).copy(),objects={k:dict(p=_np.asarray(v.get_world_pose()[0],dtype=float).copy(),q=_np.asarray(v.get_world_pose()[1],dtype=float).copy(),linear=_np.asarray(v.get_linear_velocity(),dtype=float).copy(),angular=_np.asarray(v.get_angular_velocity(),dtype=float).copy()) for k,v in _objects.items()})
_ref=_snapshot()
def _plain(x):
    if isinstance(x,dict):return {str(k):_plain(v) for k,v in x.items()}
    return _np.asarray(x).tolist()
_root.joinpath('reset_reference.json').write_text(_json.dumps(_plain(_ref),allow_nan=False))
# Keep timeline monotonic. Reset visible joint/object state, not PhysX solver caches.
for _ep in range(_count):
    _dir=_root/f'phase{_ep+1}'; _dir.mkdir()
    _os.environ['RESPONSE_DIR']=str(_dir)
    _before=float(timeline.get_current_time())
    if _ep:
        robot.set_joint_positions(_ref['qpos']); robot.set_joint_velocities(_ref['qvel'])
        for _key,_obj in _objects.items():
            _r=_ref['objects'][_key]; _obj.set_world_pose(position=_r['p'],orientation=_r['q']); _obj.set_linear_velocity(_r['linear']); _obj.set_angular_velocity(_r['angular'])
    _actual=_snapshot(); _errors={}
    for _key in ('qpos','qvel'): _errors[_key]=float(_np.max(_np.abs(_actual[_key]-_ref[_key])))
    for _key,_r in _ref['objects'].items():
        for _field,_v in _r.items():
            _a=_actual['objects'][_key][_field]; _errors[_key+'/'+_field]=float(min(_np.max(_np.abs(_a-_v)),_np.max(_np.abs(_a+_v))) if _field=='q' else _np.max(_np.abs(_a-_v)))
    _reset_ok=all(_np.isfinite(v) and v<=1e-5 for v in _errors.values()) and abs(float(timeline.get_current_time())-_before)<=1e-6
    _dir.joinpath('reset_check.json').write_text(_json.dumps(dict(episode=_ep,passed=bool(_reset_ok),max_abs_errors=_errors,actual=_plain(_actual),timeline_before=_before,timeline_after=float(timeline.get_current_time()),scope='explicit state restore; not solver-cache reset'),allow_nan=False))
    if not _reset_ok: raise RuntimeError('episode reset mismatch')
    # Execute the validated diagnostic body with original app symbols, isolated per episode.
    _ns=dict(globals()); _ns.update(locals()); exec(compile(_body.read_text(),str(_body),'exec'),_ns,_ns)
    _end=_json.loads((_dir/'isaac_end.json').read_text()); _dir.joinpath('phase_exit_codes.json').write_text(_json.dumps(dict(isaac=0 if _end['frames']==500 else 2)))
    if _end['frames']!=500: raise RuntimeError('episode incomplete')
_os.environ['RESPONSE_DIR']=str(_root)
