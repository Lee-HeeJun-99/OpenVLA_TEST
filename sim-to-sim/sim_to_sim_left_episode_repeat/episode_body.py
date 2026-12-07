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
timeline.set_looping(False); timeline.set_end_time(max(float(timeline.get_end_time()),float(timeline.get_current_time())+1900.))
_marker='/World/SensorAlignmentDiagnosticMarker'; assert not stage.GetPrimAtPath(_marker).IsValid()
with _Usd.EditContext(stage,stage.GetSessionLayer()):
    _sphere=_UG.Sphere.Define(stage,_marker); _sphere.CreateRadiusAttr(.00384); _sphere.CreateDisplayColorAttr([_Gf.Vec3f(1.,0.,1.)]); _op=_UG.Xformable(_sphere).AddTranslateOp()

_q0=np.asarray(robot.get_joint_positions(),dtype=float)[_ix].copy()
_K=np.asarray(_cam.get_intrinsics_matrix(),dtype=float); assert _K.shape==(3,3) and np.isfinite(_K).all()
_depth=.12
_grid=np.array([(u,v) for v in (220,340,460,580) for u in (140,340,540,740,940,1140)],float)
_rng=np.random.default_rng(20261206); _recent=[]
def _coded_point():
    options=[i for i,g in enumerate(_grid) if i not in _recent[-12:] and (not _recent or np.linalg.norm(g-_grid[_recent[-1]])>=120)]
    i=int(_rng.choice(options)); _recent.append(i); _recent[:]=_recent[-12:]; u,v=_grid[i]; local=np.array([(u-_K[0,2])*_depth/_K[0,0],-(v-_K[1,2])*_depth/_K[1,1],-_depth,1.]); return (np.asarray(_matrix(_path))@local)[:3],i
_point,_code=_coded_point()
with _Usd.EditContext(stage,stage.GetSessionLayer()): _op.Set(_Gf.Vec3d(*map(float,_point)))

import sys as _sys
_sys.path.insert(0,_os.environ['PACKAGE'])
from marker import find as _find
_N=500; _U=int(_os.environ["S2S_UPDATES"]); _trace=_os.environ["S2S_TRACE"]=="1"; assert _U in (2,3); _out.joinpath('isaac_config.json').write_text(_json.dumps(dict(path=_path,K=_K.tolist(),frequency=10,physics_hz=60,frames=_N,marker_seed=20261206,command='historical 4deg sinusoid',scope='native manual stepping; left only; not dynamics approval',render_hz=10,app_updates_per_sample=_U,intermediate_trace=_trace,marker_depth_m=.12,marker_radius_m=.00384),indent=2))
# Reuse the original application's manual physics route, not a new simulation context.
import ast as _ast
_settings=carb.settings.get_settings()
_setting_path='/app/player/playSimulations'
_old_play=_settings.get_as_bool(_setting_path)
assert abs(float(physics_dt)-1/60)<1e-9
assert args.physics_only_between_renders and args.disable_secondary_camera and abs(args.render_hz-10)<1e-9
assert len(cameras)==1, _mapping
_manual=_px.get_physx_simulation_interface()
_original_path=_Path(_os.environ['ISAAC_A0509_ROOT'])/'app/a0509_control_app.py'
_original_text=_original_path.read_text()
_clock_nodes=[n for n in _ast.walk(_ast.parse(_original_text)) if isinstance(n,_ast.ClassDef) and n.name==type(stage_clock).__name__]
assert len(_clock_nodes)==1, ('clock class source',type(stage_clock).__name__,len(_clock_nodes))
_clock_source=_ast.get_source_segment(_original_text,_clock_nodes[0]); assert _clock_source
_out.joinpath('manual_route.txt').write_text(_clock_source+'\n'+str(_mapping))
stage_clock.enable_manual_time()
_settings.set_bool(_setting_path,False)
_last_stamp=None; _origin=None; _prev_hash=None; _epoch=None; _fid=0; _stamp_seen=set(); _old_loop=None; _profile=[]; _saved_codes=set(); _render_calls=0; _physics_only_calls=0; _samples={}; _fail_samples={}; _fail_count=0; _raw_origin=None; _update_records=[]; _slot_start=None; _stage_records=[]; _phase_rows=[]; _phase_extra=0; _phase_confirmed=False; _previous_warm_pred=None
_out.joinpath("initial_state.json").write_text(_json.dumps(_state(),allow_nan=False))
try:
    with (_out/'isaac_frames.jsonl').open('w',buffering=1) as _log:
        for _k in range(6*(_N+6)):
            if _epoch is not None:
                
                # Batch six fixed-dt physics steps in each 100 ms wall-clock slot.
                _target=_epoch+_fid*.1
                if _k%6==0: _wall.sleep(max(0,_target-_wall.perf_counter()))
            _start=_wall.perf_counter()
            if _k%6==0: _slot_start=_start
            _cmd=_q0.copy(); _cmd[0]+=np.deg2rad(4)*np.sin(2*np.pi*max(0,_k-36)/240)
            _t0=_wall.perf_counter(); robot.apply_action(_Action(joint_positions=_cmd,joint_indices=_ix)); _t1=_wall.perf_counter()
            _n=len(_ticks)
            _manual.simulate(physics_dt,float(stage_clock.current_time)); _manual.fetch_results(); stage_clock.advance()
            _tp=_wall.perf_counter(); _physics_only_calls+=1
            assert len(_ticks)==_n+1 and abs(_ticks[-1]-1/60)<1e-6, ('manual physics tick',_k,len(_ticks)-_n)
            _after=float(stage_clock.current_time)
            if (_k+1)%6:
                _profile.append(dict(tick=_k,action_ms=(_t1-_t0)*1000,physics_ms=(_tp-_t1)*1000,marker_ms=0.,update_ms=0.,frame_get_ms=0.,rendered=False))
                continue
            _point,_code=_coded_point()
            with _Usd.EditContext(stage,stage.GetSessionLayer()): _op.Set(_Gf.Vec3d(*map(float,_point)))
            _t2=_wall.perf_counter(); _n=len(_ticks)
            _stage=[]; _durations=[]; _set_total=0.
            # Only change the number of updates during the third warmup slot.
            # Require two prior observations of stale content before toggling.
            _extra=int(_k==17 and len(_phase_rows)==2 and all(r['previous_match'] and not r['current_match'] for r in _phase_rows[1:]) and not _phase_rows[0]['current_match'])
            _phase_extra+=_extra
            _slot_updates=_U+_extra
            for _j in range(_slot_updates):
                _set0=_wall.perf_counter(); timeline.set_current_time(_after-(_slot_updates-_j)*float(physics_dt)); _set1=_wall.perf_counter()
                simulation_app.update(); _render_calls+=1; _u1=_wall.perf_counter()
                _durations.append((_u1-_set1)*1000); _set_total+=(_set1-_set0)*1000
                assert len(_ticks)==_n, ('render advanced physics',_k,_j,len(_ticks)-_n)
                if _trace:
                    _sf=_cam.get_current_frame(); _sa=np.asarray(_sf.get('rgb'))
                    _entry=dict(update=_j+1,stamp=str(_sf.get('rendering_frame')),render_time=float(_sf['rendering_time']) if _sf.get('rendering_time') is not None else None, timeline=float(timeline.get_current_time()), observed_px=None,sha256=None,candidates=None)
                    if _sa.ndim==3 and _sa.shape[:2]==(720,1280) and _sa.shape[2]>=3 and _sa.dtype==np.uint8:
                        _sa=np.ascontiguousarray(_sa[:,:,:3]); _so,_sz,_sn=_find(_sa); _entry.update(observed_px=_so.tolist() if _so is not None else None,sha256=_hash.sha256(_sa.tobytes()).hexdigest(),candidates=_sn)
                    _stage.append(_entry)
            _u0=_u1
            _f=_cam.get_current_frame(); _stamp=str(_f.get('rendering_frame')); _rt=float(_f['rendering_time']) if _f.get('rendering_time') is not None else None
            _t4=_wall.perf_counter(); _profile.append(dict(tick=_k,action_ms=(_t1-_t0)*1000,physics_ms=(_tp-_t1)*1000,marker_ms=(_t2-_tp)*1000,update_ms=(_u1-_t2)*1000,app_update_ms=sum(_durations),timeline_set_ms=_set_total,frame_get_ms=(_t4-_u1)*1000,rendered=True))
            _new=_last_stamp is not None and _stamp!=_last_stamp; _last_stamp=_stamp
            if _epoch is None:
                _wa=np.asarray(_f.get('rgb')); assert _wa.shape[:2]==(720,1280) and _wa.ndim==3 and _wa.shape[2]>=3 and _wa.dtype==np.uint8
                _wo,_warea,_wn=_find(np.ascontiguousarray(_wa[:,:,:3]))
                _WT=np.asarray(_matrix(_path)); _WR=_WT[:3,:3]/np.linalg.norm(_WT[:3,:3],axis=0); _wv=_WR.T@(_point-_WT[:3,3]); _wz=-_wv[2]
                _wp=np.array([_K[0,0]*_wv[0]/_wz+_K[0,2],-_K[1,1]*_wv[1]/_wz+_K[1,2]]) if _wz>.05 else None
                _we=float(np.linalg.norm(_wo-_wp)) if _wo is not None and _wp is not None else None
                _wprev=float(np.linalg.norm(_wo-_previous_warm_pred)) if _wo is not None and _previous_warm_pred is not None else None
                _phase_rows.append(dict(tick=_k+1,updates=_slot_updates,stamp=_stamp,expected_px=_wp.tolist() if _wp is not None else None,observed_px=_wo.tolist() if _wo is not None else None,current_error_px=_we,previous_error_px=_wprev,current_match=bool(_we is not None and _we<=5 and _wn==1),previous_match=bool(_wprev is not None and _wprev<=5 and _wn==1),candidates=_wn))
                _previous_warm_pred=_wp
                _out.joinpath('phase_calibration.json').write_text(_json.dumps(dict(rows=_phase_rows,extra_updates=_phase_extra,confirmed=False),allow_nan=False))
                if _k==35:
                    _phase_confirmed=all(r['current_match'] for r in _phase_rows[-3:])
                    _out.joinpath('phase_calibration.json').write_text(_json.dumps(dict(rows=_phase_rows,extra_updates=_phase_extra,confirmed=_phase_confirmed),allow_nan=False))
                    if not _phase_confirmed:
                        print('S2S_PHASE_CALIBRATION_FAILED',flush=True); break
                    _epoch=_wall.perf_counter()
                continue
            if _origin is None:
                _origin=_k; _origin_time=_after; _render_origin=_rt; _raw_origin=float(timeline.get_current_time())
            assert _rt is not None and _render_origin is not None
            _a=np.asarray(_f.get('rgb')); assert _a.shape[:2]==(720,1280) and _a.ndim==3 and _a.shape[2]>=3 and _a.dtype==np.uint8
            _a=np.ascontiguousarray(_a[:,:,:3]); _sha=_hash.sha256(_a.tobytes()).hexdigest(); _ready=_wall.perf_counter()
            _update_records.append(dict(frame=_fid,wall_ms=sum(_durations),first_update_ms=_durations[0],second_update_ms=_durations[1],update_ms_list=_durations,timeline=float(timeline.get_current_time()),stamp=_stamp,render_time=_rt,sha256=_sha))
            _T=np.asarray(_matrix(_path)); _R=_T[:3,:3]/np.linalg.norm(_T[:3,:3],axis=0); _v=_R.T@(_point-_T[:3,3]); _z=-_v[2]
            _pred=np.array([_K[0,0]*_v[0]/_z+_K[0,2],-_K[1,1]*_v[1]/_z+_K[1,2]]) if _z>.05 else None
            _obs,_area,_nc=_find(_a); _err=float(np.linalg.norm(_obs-_pred)) if _obs is not None and _pred is not None else None
            if _trace: _stage_records.append(dict(frame=_fid,expected_px=_pred.tolist() if _pred is not None else None,updates=_stage))
            _dup=_stamp in _stamp_seen; _stamp_seen.add(_stamp)
            _row=dict(frame=_fid,tick=len(_ticks),sim_elapsed=_after-_origin_time,render_elapsed=_rt-_render_origin if _rt is not None else None,stamp=_stamp,fresh_metadata=bool(_new and not _dup),sha256=_sha,adjacent_duplicate=_sha==_prev_hash,marker_code=_code,marker_expected_px=_pred.tolist() if _pred is not None else None,marker_observed_px=_obs.tolist() if _obs is not None else None,raw_timeline_time=float(timeline.get_current_time()),marker_error_px=_err,marker_candidates=_nc,marker_in_view=bool(_pred is not None and 35<=_pred[0]<1245 and 35<=_pred[1]<685),completion_ms=(_ready-(_epoch+_fid*.1))*1000,raw_timeline_elapsed=float(timeline.get_current_time())-_raw_origin,timeline_absolute_error_s=abs(float(timeline.get_current_time())-_after),dispatch_late_ms=(_slot_start-(_epoch+_fid*.1))*1000,diagnostic_ms=(_wall.perf_counter()-_ready)*1000)
            if _err is None or _err>5 or not _row['marker_in_view'] or _nc!=1:
                _fail_count+=1
                if len(_fail_samples)<32: _fail_samples[_fid]=_a.copy()
            _log.write(_json.dumps(_row,allow_nan=False)+'\n'); _prev_hash=_sha
            if _code not in _saved_codes:
                _samples[_code]=(_fid,_a.copy()); _saved_codes.add(_code)
            if _fid%600==0: print('Isaac frame',_fid,_row['completion_ms'],flush=True)
            _fid+=1
            if _fid==_N:
                _wall.sleep(max(0,_epoch+50-_wall.perf_counter())); break
finally:
    _elapsed=_wall.perf_counter()-_epoch if _epoch is not None else None
    for _c,(_i,_im) in _samples.items():
        _Image.fromarray(_im).save(_out/'isaac_rgb'/f'code_{_c:02d}_frame_{_i:05d}.png')
    for _i,_im in _fail_samples.items():
        _Image.fromarray(_im).save(_out/'isaac_rgb'/f'failure_frame_{_i:05d}.png')
    from marker import candidates_for as _candidate_details
    _details=[]
    for _i,_im in _fail_samples.items():
        _cs,_total=_candidate_details(_im)
        _details.append(dict(frame=_i,mask_area=_total,candidates=[dict(center_px=c.tolist(),area=int(a)) for c,a in _cs]))
    _out.joinpath('marker_failure_capture.json').write_text(_json.dumps(dict(total=_fail_count,saved=list(_fail_samples),limit=32,details=_details)))
    _out.joinpath('stage_records.json').write_text(_json.dumps(_stage_records,allow_nan=False))
    _out.joinpath('update_records.json').write_text(_json.dumps(_update_records,allow_nan=False))
    _out.joinpath('isaac_tick_profile.json').write_text(_json.dumps(_profile,allow_nan=False))
    _settings.set_bool(_setting_path,_old_play)
    _sub=None
    with _Usd.EditContext(stage,stage.GetSessionLayer()): stage.RemovePrim(_marker)
    _out.joinpath('isaac_end.json').write_text(_json.dumps(dict(frames=_fid,physics_ticks=len(_ticks),manual_physics_calls=_physics_only_calls,render_calls=_render_calls,wall_elapsed_s=_elapsed,phase_extra_updates=_phase_extra,phase_confirmed=_phase_confirmed),allow_nan=False))
if _fid != _N: print(f"S2S_FRAME_TARGET_UNMET actual={_fid} target={_N}",flush=True)
