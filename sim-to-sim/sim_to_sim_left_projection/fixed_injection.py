import os as _os,sys as _sys,json as _json
from pathlib import Path as _Path
_sys.path.insert(0,_os.environ['PACKAGE'])
from common import POINTS,CASES,HALF_PX
from pxr import Usd as _Usd,UsdGeom as _UG,UsdShade as _US,Gf as _Gf,Sdf as _Sdf
import omni.physx as _px, omni.replicator.core as _rep
from PIL import Image as _Image
_o=_Path(_os.environ['OUT']); _left='/World/a0509/link_6/tool0/left_Camera'
_cam=next(c for c in cameras.values() if str(getattr(c,'prim_path',getattr(c,'_prim_path','')))==_left)
_p=stage.GetPrimAtPath(_left); _uc=_UG.Camera(_p); _K=np.asarray(_cam.get_intrinsics_matrix(),dtype=float)
assert tuple(_cam.get_resolution())==(1280,720) and np.max(np.abs(_K-np.array([[504.761889,0,640],[0,504.761889,360],[0,0,1]])))<.001
assert np.max(np.abs(np.array(_uc.GetClippingRangeAttr().Get())-[.05,100]))<1e-5
_matrix=_UG.XformCache().GetLocalToWorldTransform(_p)
_ticks=[]; _sub=_px.get_physx_interface().subscribe_physics_step_events(lambda dt:_ticks.append(float(dt)))
timeline.pause(); _t=float(timeline.get_current_time()); _q=np.asarray(robot.get_joint_positions()).copy()
# Session-only diagnostic scene: hide existing top-level imageable roots and World children.
# Camera remains the original render product; camera visibility itself does not define its optics.
_old=stage.GetEditTarget(); _session=stage.GetSessionLayer(); _saved=_session.ExportToString()
_j=dict(K=_K.tolist(),clip=list(_uc.GetClippingRangeAttr().Get()),camera_path=_left,world_matrix=np.asarray(_matrix).tolist(),cases=[],scope='original camera render product; session-only synthetic targets; scene isolation required')
def _save():(_o/'isaac_projection.json').write_text(_json.dumps(_j,indent=2,allow_nan=False))
def _render(name):
    for _ in range(8):_rep.orchestrator.step(rt_subframes=4,delta_time=0.,pause_timeline=True)
    a=np.asarray(_cam.get_rgba()).copy(); assert a.shape==(720,1280,4) and a.dtype==np.uint8
    _Image.fromarray(a[:,:,:3]).save(_o/('isaac_'+name+'.png'))
    assert len(_ticks)==0 and abs(float(timeline.get_current_time())-_t)<1e-9
try:
    stage.SetEditTarget(_session)
    _hidden=[]
    for _root in stage.GetPseudoRoot().GetChildren():
        for _item in (_root.GetChildren() if str(_root.GetPath())=='/World' else [_root]):
            _im=_UG.Imageable(_item)
            if _im and _item.GetTypeName() not in ('RenderProduct','RenderSettings','RenderVar'):
                _im.MakeInvisible();_hidden.append(str(_item.GetPath()))
    _j['hidden_paths']=_hidden
    _path='/S2SProjectionDiagnostic'; assert not stage.GetPrimAtPath(_path)
    _xf=_UG.Xform.Define(stage,_path); _xf.AddTransformOp().Set(_matrix)
    _mat=_US.Material.Define(stage,_path+'/Material');_sh=_US.Shader.Define(stage,_path+'/Material/Shader');_sh.CreateIdAttr('UsdPreviewSurface');_sh.CreateInput('diffuseColor',_Sdf.ValueTypeNames.Color3f).Set(_Gf.Vec3f(0,0,0));_sh.CreateInput('emissiveColor',_Sdf.ValueTypeNames.Color3f).Set(_Gf.Vec3f(1,0,1));_mat.CreateSurfaceOutput().ConnectToSource(_sh.ConnectableAPI(),'surface')
    _plane=_UG.Xform.Define(stage,_path+'/Targets');_scale=_plane.AddScaleOp()
    for _i,(_u,_v) in enumerate(POINTS):
        _x=(_u-_K[0,2])/_K[0,0];_y=-(_v-_K[1,2])/_K[1,1];_h=HALF_PX/_K[0,0]
        _mesh=_UG.Mesh.Define(stage,_path+'/Targets/M'+str(_i));_mesh.CreatePointsAttr([(_x-_h,_y-_h,-1),(_x+_h,_y-_h,-1),(_x+_h,_y+_h,-1),(_x-_h,_y+_h,-1)]);_mesh.CreateFaceVertexCountsAttr([4]);_mesh.CreateFaceVertexIndicesAttr([0,1,2,3]);_mesh.CreateDoubleSidedAttr(True);_mesh.CreateSubdivisionSchemeAttr('none');_US.MaterialBindingAPI.Apply(_mesh.GetPrim()).Bind(_mat)
    for _name,_d in CASES.items():
        if _d is None:_plane.MakeInvisible()
        else:_plane.MakeVisible();_scale.Set(_Gf.Vec3f(_d))
        _render(_name);_j['cases'].append(_name);_save()
    _plane.MakeInvisible();_render('baseline_repeat')
finally:
    stage.SetEditTarget(_old);_session.ImportFromString(_saved)
    _j.update(physics_ticks=len(_ticks),timeline_delta=float(timeline.get_current_time())-_t,joint_delta=float(np.max(np.abs(np.asarray(robot.get_joint_positions())-_q))),session_restored=bool(_session.ExportToString()==_saved));_save();_sub=None
assert _j['physics_ticks']==0 and abs(_j['timeline_delta'])<1e-9 and _j['joint_delta']<1e-7 and _j['session_restored']
