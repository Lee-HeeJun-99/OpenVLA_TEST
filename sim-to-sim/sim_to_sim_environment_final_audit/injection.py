import os as _os,json as _json
from pathlib import Path as _Path
from pxr import UsdPhysics as _UP, UsdShade as _US
import omni.physx as _px
_result={'colliders':[], 'notes':'Read-only USD physics binding inspection; unbound does not prove runtime friction.'}
for _p in stage.Traverse():
    if not _p.HasAPI(_UP.CollisionAPI): continue
    _r={'path':str(_p.GetPath()),'schemas':list(_p.GetAppliedSchemas())}
    try:
        _mat,_rel=_US.MaterialBindingAPI(_p).ComputeBoundMaterial(materialPurpose='physics')
        _r['bound_material']=str(_mat.GetPath()) if _mat else None
        _r['binding_relationship']=str(_rel.GetPath()) if _rel else None
        _r['physics_material_api']=bool(_mat and _mat.GetPrim().HasAPI(_UP.MaterialAPI))
        if _r['physics_material_api']:
            _api=_UP.MaterialAPI(_mat.GetPrim())
            _r['static_friction']=_api.GetStaticFrictionAttr().Get()
            _r['dynamic_friction']=_api.GetDynamicFrictionAttr().Get()
            _r['restitution']=_api.GetRestitutionAttr().Get()
    except Exception as _e: _r['error']=repr(_e)
    _result['colliders'].append(_r)
for _name in ['get_physx_interface','get_physx_simulation_interface']:
    try: _result[_name+'_material_methods']=[x for x in dir(getattr(_px,_name)()) if 'material' in x.lower() or 'shape' in x.lower()]
    except Exception as _e: _result[_name+'_error']=repr(_e)
_Path(_os.environ['RESPONSE_DIR'],'static_material.json').write_text(_json.dumps(_result,indent=2,default=str))
