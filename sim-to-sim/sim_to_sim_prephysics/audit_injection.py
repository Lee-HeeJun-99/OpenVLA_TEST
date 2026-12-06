# Inserted into original smoke path; no authored scene edits.
import os as _os, json as _json, hashlib as _hash, traceback as _tb
from pathlib import Path as _Path
import numpy as _np
from pxr import Usd as _Usd, UsdGeom as _UG, UsdPhysics as _UP, UsdShade as _US, Sdf as _Sdf, UsdLux as _UL
import omni.physics.tensors as _tensors
import carb as _carb
_out=_Path(_os.environ['OUT']); _cache=_UG.XformCache(_Usd.TimeCode.Default())
def _sha(p):
    h=_hash.sha256()
    with open(p,'rb') as f:
        for b in iter(lambda:f.read(1048576),b''): h.update(b)
    return h.hexdigest()
def _v(v):
    if v is None or isinstance(v,(str,int,float,bool)):
        if isinstance(v,float) and not _np.isfinite(v): return str(v)
        return v
    if isinstance(v,_Sdf.AssetPath):
        p=_Path(v.resolvedPath) if v.resolvedPath else None
        return dict(path=v.path,resolved=v.resolvedPath,sha256=_sha(p) if p and p.is_file() else None)
    if hasattr(v,'GetReal') and hasattr(v,'GetImaginary'): return [float(v.GetReal()),*map(float,v.GetImaginary())]
    try: return [_v(x) for x in v]
    except TypeError: return str(v)
def _T(p): return _np.asarray(_cache.GetLocalToWorldTransform(p),dtype=float).T.tolist()
_prims={}; _layers={}; _assets={}
for _l in stage.GetUsedLayers():
    _p=_Path(_l.realPath) if _l.realPath else None
    if _p and _p.is_file(): _layers[str(_p)]=_sha(_p)
for _p in stage.Traverse():
    _path=str(_p.GetPath()); _type=str(_p.GetTypeName())
    if not (_path.startswith('/World') or _path.startswith('/Render') or _p.IsA(_UP.Scene)): continue
    _attrs={}
    for _a in _p.GetAttributes():
        _n=_a.GetName()
        if _n in ('points','faceVertexIndices','faceVertexCounts','normals','velocities') or _n.startswith('primvars:st'): continue
        try:
            _val=_v(_a.Get()); _attrs[_n]=_val
            if isinstance(_val,dict) and _val.get('resolved') and _val.get('sha256'): _assets[_val['resolved']]=_val['sha256']
        except Exception as _e: _attrs[_n]={'error':repr(_e)}
    _r=dict(type=_type,schemas=list(_p.GetAppliedSchemas()),attrs=_attrs,relationships={r.GetName():[str(y) for y in r.GetTargets()] for r in _p.GetRelationships()})
    if _p.IsA(_UG.Xformable): _r['matrix']=_T(_p)
    if _p.IsA(_UG.Mesh) or _p.IsA(_UG.Cube):
        try:
            _m,_rel=_US.MaterialBindingAPI(_p).ComputeBoundMaterial(); _r['bound_material']=str(_m.GetPath()) if _m else None
            _m,_rel=_US.MaterialBindingAPI(_p).ComputeBoundMaterial('physics'); _r['physics_material']=str(_m.GetPath()) if _m else None
        except Exception as _e: _r['material_error']=repr(_e)
    _prims[_path]=_r
(_out/'isaac_source.json').write_text(_json.dumps(dict(prims=_prims,layers=_layers,assets=_assets,meters_per_unit=_UG.GetStageMetersPerUnit(stage),up_axis=str(_UG.GetStageUpAxis(stage))),indent=2,allow_nan=False))
# Runtime PhysX material/mass/inertia values are recorded independently of authored USD.
_views={}; _view=_tensors.create_simulation_view('numpy'); _view.set_subspace_roots('/')
for _p in stage.Traverse():
    if not _p.HasAPI(_UP.RigidBodyAPI): continue
    _path=str(_p.GetPath()); _r={}; _views[_path]=_r
    try:
        _rv=_view.create_rigid_body_view(_path); _r.update(count=int(_rv.count),max_shapes=int(_rv.max_shapes))
        for _fn in ('get_masses','get_inertias','get_coms','get_material_properties','get_contact_offsets','get_rest_offsets'):
            try: _r[_fn]=_v(_np.asarray(getattr(_rv,_fn)()).tolist())
            except Exception as _e: _r[_fn+'_error']=repr(_e)
    except Exception as _e: _r['error']=repr(_e)
(_out/'isaac_runtime.json').write_text(_json.dumps(_views,indent=2,allow_nan=False))
_cams={}
for _c in cameras.values():
    _p=str(getattr(_c,'prim_path',getattr(_c,'_prim_path',''))); _r={}; _cams[_p]=_r
    for _fn in ('get_intrinsics_matrix','get_clipping_range','get_resolution','get_frequency','get_focal_length','get_horizontal_aperture','get_vertical_aperture','get_projection_type','get_projection_mode','get_lens_distortion_model','get_shutter_properties'):
        try: _r[_fn]=_v(getattr(_c,_fn)())
        except Exception as _e: _r[_fn+'_error']=repr(_e)
    _r['render_product']=str(getattr(_c,'_render_product_path',None) or _c.get_render_product_path())
_settings=_carb.settings.get_settings()
(_out/'isaac_camera.json').write_text(_json.dumps(dict(cameras=_cams,settings={k:_v(_settings.get(k)) for k in ['/rtx/post/tonemap/op','/rtx/post/tonemap/filmIso','/rtx/post/tonemap/cameraShutter','/rtx/post/tonemap/fNumber','/rtx/post/tonemap/enableSrgbToGamma','/rtx/post/histogram/enabled','/rtx/rendermode','/app/hydraEngine/waitIdle','/app/updateOrder/checkForHydraRenderComplete']}),indent=2))
# Re-read the authored composed USD in a separate USD stage (not a physics-modified runtime transform).
_stage=_Usd.Stage.Open(_os.environ['ISAAC_USD']); assert _stage
_c0=_UG.XformCache(_Usd.TimeCode.Default())
_nominal={}
for _p in _stage.Traverse():
    if not (_p.IsA(_UG.Cube) or _p.IsA(_UG.Camera) or _p.HasAPI(_UP.RigidBodyAPI) or _p.IsA(_UG.Mesh) and str(_p.GetPath()) in ('/World/Environment/Table/TopWoodSurface','/World/GroundPlane/CollisionMesh')): continue
    _nominal[str(_p.GetPath())]=dict(matrix=_np.asarray(_c0.GetLocalToWorldTransform(_p),dtype=float).T.tolist(),attrs={a.GetName():_v(a.Get()) for a in _p.GetAttributes() if a.GetName() in ('size','clippingRange','focalLength','horizontalAperture','verticalAperture','projection','horizontalApertureOffset','verticalApertureOffset')})
(_out/'isaac_nominal.json').write_text(_json.dumps(_nominal,indent=2))
_manifest=_json.loads(_Path(_os.environ['PACKAGE'],'mesh_manifest.json').read_text()); _geometry={}
for _item in _manifest:
    if _item['mode']!='collisions': continue
    _name=_item['name']; _r={}; _geometry[_name]=_r
    try:
        _p=_stage.GetPrimAtPath(_item['path']); _owner=_stage.GetPrimAtPath(_item['owner']); assert _p.IsValid() and _owner.IsValid()
        _mesh=_UG.Mesh(_p); _a=_np.asarray(_mesh.GetPointsAttr().Get(),dtype=float); _c=_np.asarray(_mesh.GetFaceVertexCountsAttr().Get(),dtype=_np.int64); _i=_np.asarray(_mesh.GetFaceVertexIndicesAttr().Get(),dtype=_np.int64)
        _local=_np.asarray(_c0.GetLocalToWorldTransform(_p))@_np.linalg.inv(_np.asarray(_c0.GetLocalToWorldTransform(_owner)))
        _xyz=_a@_local[:3,:3]+_local[3,:3]; _flip=(_mesh.GetOrientationAttr().Get()=='leftHanded')!=(_np.linalg.det(_local[:3,:3])<0)
        # All original collision meshes were triangles; do not triangulate unexpectedly changed topology.
        assert _np.all(_c==3) and _i.size==3*len(_c), 'Non-triangular source geometry'
        _tri=_i.reshape(-1,3); _tri=_tri[:,::-1] if _flip else _tri
        _file=_Path(_item['file']); assert _file.is_file()
        with _file.open() as _f: _ov=_np.loadtxt((l[2:] for l in _f if l.startswith('v ')),dtype=float).reshape(-1,3)
        with _file.open() as _f: _of=_np.loadtxt((l[2:] for l in _f if l.startswith('f ')),dtype=_np.int64).reshape(-1,3)-1
        _same=_xyz.shape==_ov.shape; _fd=_tri.shape==_of.shape and _np.array_equal(_tri,_of)
        _r.update(path=_item['path'],owner=_item['owner'],obj=str(_file),obj_sha256=_sha(_file),source_vertices=len(_xyz),source_faces=len(_tri),obj_vertices=len(_ov),obj_faces=len(_of),source_bounds=[_xyz.min(0).tolist(),_xyz.max(0).tolist()],max_vertex_error_m=float(_np.max(_np.linalg.norm(_xyz-_ov,axis=1))) if _same else None,face_indices_exact=bool(_fd),source_collision_schema=list(_p.GetAppliedSchemas()),source_collision_attrs={a.GetName():_v(a.Get()) for a in _p.GetAttributes() if 'physics' in a.GetName().lower() or 'physx' in a.GetName().lower()})
        _r['pass']=bool(_same and _fd and _r['max_vertex_error_m']<=1e-7)
    except Exception as _e: _r.update(error=repr(_e),traceback=_tb.format_exc(),**{'pass':False})
    (_out/'source_collision.json').write_text(_json.dumps(_geometry,indent=2))
# Record UVs on the actual two source visual meshes (small geometry only).
_uvs={}
for _path in ('/World/Environment/Table/TopWoodSurface','/World/GroundPlane/CollisionMesh'):
    try:
        _p=stage.GetPrimAtPath(_path); assert _p.IsValid(); _mesh=_UG.Mesh(_p); _uv=_UG.PrimvarsAPI(_p).GetPrimvar('st'); assert _uv and _uv.HasValue()
        _uvs[_path]=dict(points=_v(_mesh.GetPointsAttr().Get()),face_counts=_v(_mesh.GetFaceVertexCountsAttr().Get()),face_indices=_v(_mesh.GetFaceVertexIndicesAttr().Get()),uv=_v(_uv.ComputeFlattened()),interpolation=str(_uv.GetInterpolation()),matrix=_T(_p))
    except Exception as _e: _uvs[_path]=dict(error=repr(_e))
(_out/'isaac_uv.json').write_text(_json.dumps(_uvs,indent=2))
