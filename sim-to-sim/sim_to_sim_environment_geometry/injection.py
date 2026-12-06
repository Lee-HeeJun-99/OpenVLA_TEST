import os as _os, json as _json, hashlib as _hash
from pathlib import Path as _Path
from pxr import UsdShade as _Shade, UsdGeom as _Geom, Sdf as _Sdf, Usd as _Usd
import carb as _carb

def _value(v):
    if v is None or isinstance(v,(str,int,float,bool)): return v
    if isinstance(v,_Sdf.AssetPath):
        p=_Path(v.resolvedPath) if v.resolvedPath else None
        return {'authored_path':v.path,'resolved_path':v.resolvedPath,'sha256':_hash.sha256(p.read_bytes()).hexdigest() if p and p.is_file() else None}
    try: return [_value(x) for x in v]
    except TypeError: return str(v)
_result={'prims':[], 'settings':{}, 'layers':[x.identifier for x in stage.GetUsedLayers()], 'time_code': 'default', 'meters_per_unit':_Geom.GetStageMetersPerUnit(stage)}
_cache=_Geom.XformCache(_Usd.TimeCode.Default())
for _p in stage.Traverse():
    _type=str(_p.GetTypeName()); _path=str(_p.GetPath())
    if not (_path.startswith('/World') or _path.startswith('/Render') or 'PhysicsScene' in _type): continue
    _r={'path':_path,'type':_type,'attributes':{},'relationships':{},'schemas':list(_p.GetAppliedSchemas())}
    for _a in _p.GetAttributes():
        _n=_a.GetName()
        if _n in ('points','faceVertexIndices','faceVertexCounts','normals','velocities'): continue
        try:
            _v=_value(_a.Get()); _r['attributes'][_n]={'value':_v,'type':str(_a.GetTypeName()),'authored':_a.HasAuthoredValueOpinion(),'connections':[str(x) for x in _a.GetConnections()]}
        except Exception as _e: _r['attributes'][_n]={'error':repr(_e)}
    _r['relationships']={x.GetName():[str(y) for y in x.GetTargets()] for x in _p.GetRelationships()}
    if _type in ('Mesh','Cube','Plane','GeomSubset'):
        try:
            _mat,_rel=_Shade.MaterialBindingAPI(_p).ComputeBoundMaterial(); _r['bound_material']=str(_mat.GetPath()) if _mat else None
        except Exception as _e: _r['binding_error']=repr(_e)
    if _p.IsA(_Geom.Xformable): _r['world_matrix_row_vector']=[list(x) for x in _cache.GetLocalToWorldTransform(_p)]
    _result['prims'].append(_r)
_s=_carb.settings.get_settings()
for _k in ['/rtx','/rtx/post','/rtx/post/tonemap','/rtx/sceneDb','/renderer','/app/renderer','/rtx/ecoMode/enabled']:
    try: _result['settings'][_k]=_value(_s.get(_k))
    except Exception as _e: _result['settings'][_k]={'error':repr(_e)}
_Path(_os.environ['RESPONSE_DIR'],'isaac_render_inputs.json').write_text(_json.dumps(_result,indent=2,default=str))

import os as _os, json as _json
from pathlib import Path as _Path
import omni.physics.tensors as _tensors
from pxr import UsdPhysics as _UP, UsdShade as _US
import traceback as _tb
_view = _tensors.create_simulation_view('numpy')
_view.set_subspace_roots('/')
_result = {'views':{}, 'stage':[], 'notes':'Raw runtime tensor material properties; no values changed.'}
for _path in [str(_p.GetPath()) for _p in stage.Traverse() if _p.HasAPI(_UP.RigidBodyAPI)] + ['/World/Environment/Table/Top']:
    _row={}; _result['views'][_path]=_row
    try:
        _v=_view.create_rigid_body_view(_path)
        _row['count']=int(_v.count)
        _row['max_shapes']=int(_v.max_shapes)
        if _v.count < 1: raise RuntimeError('No rigid body found')
        for _method in ['get_material_properties','get_contact_offsets','get_rest_offsets','get_masses','get_inertias','get_coms']:
            try: _row[_method]=np.asarray(getattr(_v,_method)()).tolist()
            except Exception as _e: _row[_method+'_error']=repr(_e)
    except Exception as _e: _row['error']=repr(_e)
for _p in stage.Traverse():
    if not (_p.IsA(_UP.Scene) or _p.HasAPI(_UP.CollisionAPI) or _p.HasAPI(_UP.MaterialAPI) or _p.HasAPI(_UP.ArticulationRootAPI)):
        continue
    _attrs={}
    for _a in _p.GetAttributes():
        if any(_s in _a.GetName().lower() for _s in ('physx','physics','friction','restitution')):
            _attrs[_a.GetName()]={'value':str(_a.Get()),'authored':_a.HasAuthoredValueOpinion()}
    _result['stage'].append({'path':str(_p.GetPath()),'schemas':list(_p.GetAppliedSchemas()),'attributes':_attrs})
_Path(_os.environ['RESPONSE_DIR'],'runtime_contact.json').write_text(_json.dumps(_result,indent=2,allow_nan=False))

# Source topology and UVs, including face-varying indices, without changing the stage.
_surface={}
for _p in stage.Traverse():
    if not _p.IsA(_Geom.Mesh): continue
    _path=str(_p.GetPath()); _mesh=_Geom.Mesh(_p)
    _uv=_Geom.PrimvarsAPI(_p).GetPrimvar('st')
    _r={'points':_value(_mesh.GetPointsAttr().Get()),'face_counts':_value(_mesh.GetFaceVertexCountsAttr().Get()),'face_indices':_value(_mesh.GetFaceVertexIndicesAttr().Get()),'world_matrix_row_vector':[list(x) for x in _cache.GetLocalToWorldTransform(_p)],'schemas':list(_p.GetAppliedSchemas()),'visibility':str(_Geom.Imageable(_p).ComputeVisibility())}
    if _uv and _uv.HasValue():
        _r['uv']={'values':_value(_uv.Get()),'indices':_value(_uv.GetIndices()),'flattened':_value(_uv.ComputeFlattened()),'interpolation':str(_uv.GetInterpolation())}
    _surface[_path]=_r
_static={}
for _p in stage.Traverse():
    if not _p.HasAPI(_UP.CollisionAPI): continue
    if not (str(_p.GetPath()).startswith('/World/Environment/Table') or str(_p.GetPath()).startswith('/World/GroundPlane')): continue
    _r={'attributes':{},'material':None}
    try:
        _mat,_rel=_Shade.MaterialBindingAPI(_p).ComputeBoundMaterial('physics')
        if _mat:
            _r['material']=str(_mat.GetPath());_r['material_attributes']={a.GetName():_value(a.Get()) for a in _mat.GetPrim().GetAttributes()}
    except Exception as _e: _r['binding_error']=repr(_e)
    _r['attributes']={a.GetName():_value(a.Get()) for a in _p.GetAttributes() if any(k in a.GetName().lower() for k in ('physics','friction','restitution','collision'))}
    _static[str(_p.GetPath())]=_r
_Path(_os.environ['RESPONSE_DIR'],'source_geometry.json').write_text(_json.dumps({'meshes':_surface,'static_collision':_static},default=str))
