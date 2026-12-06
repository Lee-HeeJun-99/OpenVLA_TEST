import os as _os,json as _json
from pathlib import Path as _Path
from pxr import Usd as _Usd,UsdGeom as _UG,UsdPhysics as _UP,UsdShade as _US,PhysxSchema as _PS,Gf as _Gf
from isaacsim.core.prims import RigidPrim as _Rigid
import omni.physx as _px
from protocol import MASS as _mass,HALF as _half,PLACES as _places,trial as _trial
_out=_Path(_os.environ['RESPONSE_DIR']); _results=[]
assert abs(_UG.GetStageMetersPerUnit(stage)-1)<1e-6
# Stop/restart to create independent test rigid bodies. Only session-layer additions.
timeline.stop();simulation_app.update()
with _Usd.EditContext(stage,stage.GetSessionLayer()):
    _mat=_US.Material.Define(stage,'/World/FrictionAuditMaterial'); _api=_UP.MaterialAPI.Apply(_mat.GetPrim());_api.CreateStaticFrictionAttr(.5);_api.CreateDynamicFrictionAttr(.5);_api.CreateRestitutionAttr(0.)
    _pm=_PS.PhysxMaterialAPI.Apply(_mat.GetPrim());_pm.CreateFrictionCombineModeAttr('average');_pm.CreateRestitutionCombineModeAttr('average')
    for _name,_loc in _places.items():
        _cube=_UG.Cube.Define(stage,'/World/FrictionAudit_'+_name);_cube.CreateSizeAttr(2.);_xf=_UG.Xformable(_cube);_xf.AddTranslateOp().Set(_Gf.Vec3d(_loc[0],_loc[1],_loc[2]+_half[2]+.003));_xf.AddScaleOp().Set(_Gf.Vec3d(*map(float,_half)))
        _p=_cube.GetPrim();_UP.CollisionAPI.Apply(_p);_UP.RigidBodyAPI.Apply(_p);_UP.MassAPI.Apply(_p).CreateMassAttr(_mass)
        _rb=_PS.PhysxRigidBodyAPI.Apply(_p);_rb.CreateLinearDampingAttr(0.);_rb.CreateAngularDampingAttr(0.);_rb.CreateSleepThresholdAttr(0.)
        _US.MaterialBindingAPI.Apply(_p).Bind(_mat,materialPurpose='physics')
timeline.set_looping(False);timeline.set_end_time(120.);timeline.play();simulation_app.update()
_views={n:_Rigid(prim_paths_expr='/World/FrictionAudit_'+n,name='audit_'+n) for n in _places}
for _v in _views.values():_v.initialize();assert _v.count==1
_ticks=[];_sub=_px.get_physx_interface().subscribe_physics_step_events(lambda dt:_ticks.append(float(dt)))
try:
    for _name,_loc in _places.items():
        _v=_views[_name]
        def _read():
            p,q=_v.get_world_poses();return np.asarray(p)[0],np.asarray(q)[0],np.asarray(_v.get_linear_velocities())[0],np.asarray(_v.get_angular_velocities())[0]
        def _reset(velocity=0.,settled=False):
            if not settled:_v.set_world_poses(positions=np.array([[_loc[0],_loc[1],_loc[2]+_half[2]+.003]],dtype=np.float32),orientations=np.array([[1,0,0,0]],dtype=np.float32))
            _v.set_linear_velocities(np.array([[0,velocity,0]],dtype=np.float32));_v.set_angular_velocities(np.zeros((1,3),dtype=np.float32))
        def _step(f):
            _n=len(_ticks)
            if f:_v.apply_forces_and_torques_at_pos(forces=np.array([[0,f,0]],dtype=np.float32),is_global=True)
            simulation_app.update();assert len(_ticks)==_n+1 and abs(_ticks[-1]-1/60)<1e-6,('physics steps',len(_ticks)-_n)
        for _mode in ('static','dynamic'):
            for _r in range(3):
                _res=_trial(_reset,_read,_step,1/60,_mode,_r);_res.update(surface=_name,engine='isaac',variant='original');_results.append(_res);print(_name,_mode,_r,_res['mu'],flush=True)
                _out.joinpath('isaac.json').write_text(_json.dumps(_results,indent=2,allow_nan=False))
finally:
    _sub=None
    _out.joinpath('isaac.json').write_text(_json.dumps(_results,indent=2,allow_nan=False))
# Exit before original smoke report uses views invalidated by timeline restart.
raise SystemExit(0)
