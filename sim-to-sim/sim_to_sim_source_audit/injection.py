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
    if not (_type in ('Material','Shader','GeomSubset','Mesh','Cube','Plane','Camera') or 'Light' in _type or _path.startswith('/Render')): continue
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
