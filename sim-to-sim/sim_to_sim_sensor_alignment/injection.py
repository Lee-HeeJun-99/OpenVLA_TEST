import os as _os, json as _json, hashlib as _hash, time as _wall
from pathlib import Path as _Path
from pxr import Usd as _Usd, UsdGeom as _UG, Gf as _Gf
from PIL import Image as _Image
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
    _sphere=_UG.Sphere.Define(stage,_marker); _sphere.CreateRadiusAttr(.035); _sphere.CreateDisplayColorAttr([_Gf.Vec3f(1.,0.,1.)]); _op=_UG.Xformable(_sphere).AddTranslateOp()
_rows=[]; _updates=[]; _origin=None; _origin_time=None; _last_stamp=None; _last_saved=None; _render_origin=None
_out.joinpath('isaac_config.json').write_text(_json.dumps(dict(names=_names,path=_path,mapping=_mapping,frequency=float(_cam.get_frequency()),diagnostic_marker=True,controller_modified=False),indent=2))
try:
    for _k in range(660):
        # 0=center, 1=side. Hold each marker phase until the next scheduled capture.
        _phase=len(_rows)%2 if len(_rows)<100 else 1
        _mat=_UG.XformCache(_Usd.TimeCode.Default()).GetLocalToWorldTransform(_prim)
        with _Usd.EditContext(stage,stage.GetSessionLayer()): _op.Set(_mat.Transform(_Gf.Vec3d(.09 if _phase else 0.,0.,-.30)))
        _n=len(_ticks); _before=float(timeline.get_current_time()); _pre=_state() if _k>=36 else None; _wall0=_wall.perf_counter()
        simulation_app.update(); _wall1=_wall.perf_counter(); _after=float(timeline.get_current_time())
        assert len(_ticks)==_n+1 and abs(_ticks[-1]-1/60)<1e-6, 'Physics callback mismatch'
        _f=_cam.get_current_frame(); _stamp=str(_f.get('rendering_frame')); _rt=float(_f['rendering_time']) if _f.get('rendering_time') is not None else None
        _new=_stamp!=_last_stamp and _last_stamp is not None; _last_stamp=_stamp
        _valid=_rt is not None and _f.get('rendering_frame') is not None
        if _origin is None and _k>=36 and _new and _valid:
            _origin=len(_ticks); _origin_time=_after; _render_origin=_rt
        _scheduled=_origin is not None and (len(_ticks)-_origin)%6==0 and len(_rows)<100
        _updates.append(dict(tick=len(_ticks),timeline=_after,stamp=_stamp,rendering_time=_rt,new_metadata=_new,scheduled=_scheduled,marker_phase=_phase))
        if _scheduled:
            _a=np.asarray(_f.get('rgb')); assert _a.shape[:2]==(720,1280) and _a.ndim==3 and _a.shape[2]>=3,_a.shape
            if np.issubdtype(_a.dtype,np.floating): _a=np.clip(_a*(255 if _a.max()<=1 else 1),0,255)
            _a=np.ascontiguousarray(_a[:,:,:3],dtype=np.uint8); _sha=_hash.sha256(_a.tobytes()).hexdigest(); _roi=_a[320:400,600:680].astype(float); _rgb=_roi.mean(axis=(0,1)); _mag=float(np.mean((_roi[:,:,0]-_roi[:,:,1]>45)&(_roi[:,:,2]-_roi[:,:,1]>45)))
            _fid=len(_rows); _file=f'isaac_rgb/{_fid:03d}.png'; _Image.fromarray(_a).save(_out/_file)
            _rows.append(dict(frame_id=_fid,target_time=_fid/10,tick=len(_ticks),time=_after-_origin_time,timeline=_after,rendering_time=_rt,rendering_elapsed=_rt-_render_origin if _rt is not None else None,stamp=_stamp,fresh_metadata=_new and _stamp!=_last_saved,sha256=_sha,image=_file,marker_phase=_phase,center_rgb=_rgb.tolist(),center_magenta_fraction=_mag,wall_update_s=_wall1-_wall0,pre_state=_pre,state=_state(),pre_timeline=_before))
            _last_saved=_stamp
            if _fid%10==0: _out.joinpath('isaac_frames.json').write_text(_json.dumps(_rows,allow_nan=False)); print('sensor frame',_fid,flush=True)
        if len(_rows)==100 and len(_ticks)>=_origin+600: break
finally:
    _sub=None
    _out.joinpath('isaac_frames.json').write_text(_json.dumps(_rows,allow_nan=False)); _out.joinpath('isaac_updates.json').write_text(_json.dumps(_updates,allow_nan=False))
    with _Usd.EditContext(stage,stage.GetSessionLayer()): stage.RemovePrim(_marker)
assert len(_rows)==100 and len(_ticks)>=_origin+600, 'Incomplete 10 s collection'
