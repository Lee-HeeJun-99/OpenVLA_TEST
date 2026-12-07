# Read-only collision geometry inspection; never step simulation here.
import os as _os, json as _json
from pathlib import Path as _Path
from pxr import Usd as _Usd, UsdGeom as _UG, UsdPhysics as _UP
import omni.physx as _px
_o=_Path(_os.environ['RESPONSE_DIR']); timeline.pause()
_ticks=[]; _sub=_px.get_physx_interface().subscribe_physics_step_events(lambda dt:_ticks.append(float(dt)))
_t=float(timeline.get_current_time()); _q=np.asarray(robot.get_joint_positions()).copy()
_cache=_UG.XformCache(_Usd.TimeCode.Default())
_links={'base','link_1','link_2','link_3','link_4','link_5','link_6','tool1_1','tool1_2'}
def _mat(p):return np.asarray(_cache.GetLocalToWorldTransform(p),dtype=float).T
def _vec(v):return [float(x) for x in v]
def _jsonval(v):
    if v is None or isinstance(v,(int,float,bool,str)):return v
    try:return [_jsonval(x) for x in v]
    except Exception:return str(v)
def _save():(_o/'isaac_collision.json').write_text(_json.dumps(_result,indent=2,allow_nan=False))
_result={'meters_per_unit':float(_UG.GetStageMetersPerUnit(stage)),'rows':[],'physics_ticks':None,'cooking_load_error':None}
_cook=_px.get_physx_cooking_interface()
_interfaces={'cooking':_cook,'physx':_px.get_physx_interface()}
_result['interface_inventory']={k:[n for n in dir(v) if any(t in n.lower() for t in ('mesh','convex','cook','shape'))] for k,v in _interfaces.items()}
_candidates=[(k,v) for k,v in _interfaces.items() if callable(getattr(v,'get_nb_convex_mesh_data',None)) and callable(getattr(v,'get_convex_mesh_data',None))]
_result['cooked_api_interface']=_candidates[0][0] if _candidates else None
_cook=_candidates[0][1] if _candidates else None
_result['traversal']='Usd.PrimRange.Stage with TraverseInstanceProxies'
_save()
# Use existing loaded physics first. If the cache is absent, record it; no forced reload of an active articulation.
for _p in _Usd.PrimRange.Stage(stage, _Usd.TraverseInstanceProxies()):
    if not _p.HasAPI(_UP.CollisionAPI):continue
    _path=str(_p.GetPath()); _enabled=_UP.CollisionAPI(_p).GetCollisionEnabledAttr().Get()
    _anc=_p
    while _anc and _anc.GetName() not in _links and not _anc.IsPseudoRoot():_anc=_anc.GetParent()
    _link=str(_anc.GetName()) if _anc and not _anc.IsPseudoRoot() else None
    _row={'path':_path,'type':str(_p.GetTypeName()),'enabled':bool(_enabled),'link':_link,'world_matrix':_mat(_p).tolist(),'schemas':list(_p.GetAppliedSchemas()),'attributes':{a.GetName():_jsonval(a.Get()) for a in _p.GetAttributes() if 'collision' in a.GetName().lower() or a.GetName() in ('size','radius','height','axis','extent')},'hulls':[], 'instance_proxy':bool(_p.IsInstanceProxy()), 'prototype_path':str(_p.GetPrimInPrototype().GetPath()) if _p.IsInstanceProxy() else None}
    if _p.IsA(_UG.Mesh):
        _row['approximation']=str(_UP.MeshCollisionAPI(_p).GetApproximationAttr().Get())
        _raw=np.asarray([_vec(v) for v in _UG.Mesh(_p).GetPointsAttr().Get()],dtype=float)
        _row['raw_local_vertices']=_raw.tolist()
        if _link:
            _rel=np.linalg.inv(_mat(_anc))@_mat(_p);_row['mesh_to_link']=_rel.tolist()
        try:
            if _cook is None: raise RuntimeError("No compatible cooked hull API exposed; inventory recorded")
            _n=int(_cook.get_nb_convex_mesh_data(_path));_row['hull_count']=_n
            for _i in range(_n):
                _h=_cook.get_convex_mesh_data(_path,_i)
                _row['hulls'].append({'vertices':[_vec(v) for v in _h['vertices']],'indices':[int(x) for x in _h['indices']],'polygons':[{'index_base':int(x['index_base']),'num_vertices':int(x['num_vertices'])} for x in _h['polygons']], 'num_polygons':int(_h['num_polygons'])})
        except Exception as _e:_row['cooking_error']=repr(_e)
    _result['rows'].append(_row);_save()
_result.update(physics_ticks=len(_ticks),timeline_delta_s=float(timeline.get_current_time())-_t,max_joint_delta=float(np.max(np.abs(np.asarray(robot.get_joint_positions())-_q))))
_save();_sub=None
assert _result['physics_ticks']==0 and abs(_result['timeline_delta_s'])<1e-9 and _result['max_joint_delta']<=1e-7
