import os as _os, json as _json
from pathlib import Path as _Path
from pxr import Usd as _Usd, UsdGeom as _Geom, UsdPhysics as _UP, UsdShade as _Shade
import numpy as _np
_manifest=_json.loads(_Path(_os.environ['MESH_MANIFEST']).read_text())
_cache=_Geom.XformCache(_Usd.TimeCode.Default())
_rows=[]
for _e in _manifest:
 if _e['mode']!='collisions': continue
 _p=stage.GetPrimAtPath(_e['path']); _owner=stage.GetPrimAtPath(_e['owner'])
 _r={'name':_e['name'],'path':_e['path'],'owner':_e['owner'],'valid':bool(_p)}
 if _p and _owner:
  _mesh=_Geom.Mesh(_p); _v=_np.asarray(_mesh.GetPointsAttr().Get(),float)
  _T=_np.asarray(_cache.GetLocalToWorldTransform(_p))@_np.linalg.inv(_np.asarray(_cache.GetLocalToWorldTransform(_owner)))
  _v=(_v@_T[:3,:3])+_T[3,:3]
  _r.update(vertices=len(_v),bounds=[_v.min(0).tolist(),_v.max(0).tolist()],instance_proxy=_p.IsInstanceProxy(),collision_api=_p.HasAPI(_UP.CollisionAPI),approximation=str(_p.GetAttribute('physics:approximation').Get()),enabled=str(_p.GetAttribute('physics:collisionEnabled').Get()))
 _rows.append(_r)
_static=[]
for _p in stage.Traverse():
 if not _p.HasAPI(_UP.CollisionAPI) or not str(_p.GetPath()).startswith(('/World/GroundPlane','/World/Environment/Table')): continue
 _mat,_rel=_Shade.MaterialBindingAPI(_p).ComputeBoundMaterial('physics')
 _static.append({'path':str(_p.GetPath()),'material':str(_mat.GetPath()) if _mat else None,'physics_material_api':bool(_mat and _mat.GetPrim().HasAPI(_UP.MaterialAPI)),'attributes':{a.GetName():str(a.Get()) for a in _mat.GetPrim().GetAttributes()} if _mat else {}})
_Path(_os.environ['RESPONSE_DIR'],'collision_source.json').write_text(_json.dumps({'collision':_rows,'static':_static},indent=2))
