import os as _os, json as _json, hashlib as _hash, inspect as _inspect, time as _time
from pathlib import Path as _Path
import omni.physx as _px
from pxr import Usd as _Usd, UsdGeom as _UG, Gf as _Gf
from PIL import Image as _Image
_out=_Path(_os.environ['RESPONSE_DIR'])
_mode=_os.environ['CAMERA_MODE']
_info={'mode':_mode,'camera':{},'settings':{},'source_matches':[]}
import carb as _carb
for _key in ['/app/runLoops/main/rateLimitFrequency','/app/runLoops/main/rateLimitEnabled','/app/player/useFixedTimeStepping','/app/player/targetFramerate','/rtx/rendermode']:
    _info['settings'][_key]=str(_carb.settings.get_settings().get(_key))
for _key,_cam in cameras.items():
    _ci={}
    for _method in ['get_frequency','get_dt','set_frequency','set_dt','get_current_frame','get_rgba']:
        try:
            _fn=getattr(_cam,_method)
            _ci[_method+'_source']=_inspect.getsource(_fn)
            if _method in ['get_frequency','get_dt']: _ci[_method+'_before']=str(_fn())
        except Exception as _e: _ci[_method+'_error']=repr(_e)
    _info['camera'][_key]=_ci
    if _mode!='original':
        try: _cam.set_frequency(int(_mode))
        except Exception as _e: _ci['set_error']=repr(_e)
    try: _ci['frequency_after']=str(_cam.get_frequency())
    except Exception as _e: _ci['frequency_after_error']=repr(_e)
for _p in [_Path(_os.environ['ISAAC_A0509_ROOT'])/'app/a0509_control_app.py',_Path(_os.environ['ISAAC_A0509_ROOT'])/'app/a0509_control/isaac_runtime.py']:
    for _i,_line in enumerate(_p.read_text().splitlines(),1):
        if any(_s in _line.lower() for _s in ['frequency','rendering_dt','physics_dt','get_rgba','simulation_app.update','set_dt','camera_fps','render_fps','rendering_interval']):
            _info['source_matches'].append([str(_p),_i,_line])
_out.joinpath('config.json').write_text(_json.dumps(_info,indent=2,default=str))
_ticks=[]; _sub=_px.get_physx_interface().subscribe_physics_step_events(lambda dt:_ticks.append(float(dt)))
timeline.set_looping(False); timeline.set_end_time(max(float(timeline.get_end_time()),float(timeline.get_current_time())+60.))
# Session-layer diagnostic visual only; no collision or controller changes.
_markers={}
with _Usd.EditContext(stage,stage.GetSessionLayer()):
    for _key,_name in [('primary','left_Camera'),('secondary','right_Camera')]:
        _path='/World/a0509/link_6/tool0/'+_name+'/SyncAuditMarker'
        _sphere=_UG.Sphere.Define(stage,_path); _sphere.CreateRadiusAttr(.018); _sphere.CreateDisplayColorAttr([_Gf.Vec3f(1.,.05,.7)])
        _op=_UG.Xformable(_sphere).AddTranslateOp(); _op.Set(_Gf.Vec3d(0,0,-.25)); _markers[_key]=_op
_rows=[]; _prev={}; _last={}; _start=_time.monotonic()
for _k in range(150):
    # 30 warm-up updates, then 120 measured; marker cycles spatially to expose stale RGB.
    _marker_x= .045*np.sin(2*np.pi*_k/37.)
    with _Usd.EditContext(stage,stage.GetSessionLayer()):
        for _op in _markers.values(): _op.Set(_Gf.Vec3d(float(_marker_x),0,-.25))
    _n=len(_ticks); _before=float(timeline.get_current_time()); simulation_app.update(); _after=float(timeline.get_current_time())
    _r={'index':_k,'warmup':_k<30,'time_before':_before,'time_after':_after,'wall_s':_time.monotonic()-_start,'physics_steps':len(_ticks)-_n,'physics_dt':_ticks[_n:],'marker_x':float(_marker_x),'qpos':np.asarray(robot.get_joint_positions()).tolist(),'objects':{str(k):[np.asarray(v).tolist() for v in c.get_world_pose()] for k,c in runtime.target_cubes.items()},'camera':{}}
    for _key,_cam in cameras.items():
        _c={}
        try:
            _f=_cam.get_current_frame(); _c['stamp']=str(_f.get('rendering_frame')); _c['rendering_time']=float(_f['rendering_time']) if _f.get('rendering_time') is not None else None
            _a=np.asarray(_cam.get_rgba()); _c['shape']=list(_a.shape)
            if _a.ndim!=3 or _a.shape[2]<3 or _a.size==0: raise ValueError('invalid RGB')
            if np.issubdtype(_a.dtype,np.floating): _a=np.clip(_a*(255 if _a.max()<=1 else 1),0,255)
            _a=np.ascontiguousarray(_a[:,:,:3],dtype=np.uint8); _c['sha256']=_hash.sha256(_a.tobytes()).hexdigest(); _c['rgb_changed']=_key in _prev and _c['sha256']!=_prev[_key]; _prev[_key]=_c['sha256']
            if _key in _last: _c['mae']=float(np.abs(_a.astype(np.int16)-_last[_key]).mean()/255)
            _last[_key]=_a.copy()
            if _k in [30,31,32,33,34,35,60,90,149]: _Image.fromarray(_a).save(_out/f'{_key}_{_k:03}.png')
        except Exception as _e: _c['error']=repr(_e)
        _r['camera'][_key]=_c
    _rows.append(_r)
    if _k%15==0: _out.joinpath('samples.json').write_text(_json.dumps(_rows,default=str))
_sub=None
_out.joinpath('samples.json').write_text(_json.dumps(_rows,default=str))
with _Usd.EditContext(stage,stage.GetSessionLayer()):
    for _key,_name in [('primary','left_Camera'),('secondary','right_Camera')]: stage.RemovePrim('/World/a0509/link_6/tool0/'+_name+'/SyncAuditMarker')
