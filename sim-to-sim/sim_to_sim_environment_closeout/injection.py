import os as _os, json as _json
from pathlib import Path as _Path
from fractions import Fraction as _Fraction
from pxr import UsdPhysics as _UP, UsdGeom as _UG, Usd as _Usd
import omni.physx as _px
import carb as _carb
_out=_Path(_os.environ['RESPONSE_DIR'])
_report={'raycasts':[], 'notes':'Read-only runtime raycasts; missing material path is not proof of friction.'}
for _label,_origin in [('table_a',(0.85,0.4,1.4)),('table_b',(0.85,-0.4,1.4)),('floor_a',(2.,2.,1.4)),('floor_b',(-2.,2.,1.4))]:
    _row={'label':_label,'origin':_origin}
    try:
        _hit=_px.get_physx_scene_query_interface().raycast_closest(_carb.Float3(*_origin),_carb.Float3(0,0,-1),3.)
        _row['hit']={str(k):str(v) for k,v in _hit.items()}
        _mat=str(_hit.get('material',''))
        if _mat.startswith('/'):
            _p=stage.GetPrimAtPath(_mat)
            if _p.IsValid() and _p.HasAPI(_UP.MaterialAPI):
                _api=_UP.MaterialAPI(_p)
                _row['friction']=[_api.GetStaticFrictionAttr().Get(),_api.GetDynamicFrictionAttr().Get()]
                _row['restitution']=_api.GetRestitutionAttr().Get()
    except Exception as _e: _row['error']=repr(_e)
    _report['raycasts'].append(_row)
_out.joinpath('static_raycast.json').write_text(_json.dumps(_report,indent=2,default=str))
# Record ordinary update sequence. No additional commands or controller changes.
_ticks=[]
_sub=_px.get_physx_interface().subscribe_physics_step_events(lambda dt:_ticks.append(float(dt)))
timeline.set_looping(False)
timeline.set_end_time(max(float(timeline.get_end_time()),float(timeline.get_current_time())+30.))
_rows=[]
for _k in range(120):
    _before=float(timeline.get_current_time()); _count=len(_ticks)
    simulation_app.update()
    _after=float(timeline.get_current_time())
    _cache=_UG.XformCache(_Usd.TimeCode.Default())
    _row={'index':_k,'timeline_before':_before,'timeline_after':_after,'physics_steps':len(_ticks)-_count,'physics_dt':_ticks[_count:],'qpos':np.asarray(robot.get_joint_positions()).tolist(),'qvel':np.asarray(robot.get_joint_velocities()).tolist(),'objects':{},'camera':{}}
    for _color,_cube in runtime.target_cubes.items():
        _row['objects'][str(_color)]=[np.asarray(v).tolist() for v in _cube.get_world_pose()]
    for _key,_cam in cameras.items():
        _f=_cam.get_current_frame(); _meta=_f.get('rendering_frame'); _r={'raw_stamp':str(_meta),'rendering_time':str(_f.get('rendering_time'))}
        if isinstance(_meta,dict):
            _r['stamp_s']=float(_Fraction(int(_meta['referenceTimeNumerator']),int(_meta['referenceTimeDenominator'])))
        _name={'primary':'left_Camera','secondary':'right_Camera'}.get(_key)
        if _name:
            _r['world_matrix']=np.asarray(_cache.GetLocalToWorldTransform(stage.GetPrimAtPath('/World/a0509/link_6/tool0/'+_name))).T.tolist()
        _row['camera'][_key]=_r
    _rows.append(_row)
_sub=None
_out.joinpath('sync.json').write_text(_json.dumps({'samples':_rows,'note':'Timestamp audit only. State sampled after update; exact exposure-state association is not assumed.'},indent=2,default=str))
