import os as _os,json as _json,hashlib as _hash
from pathlib import Path as _Path
from pxr import UsdShade as _Shade
_manifest=_json.loads(_Path(_os.environ['MESH_MANIFEST']).read_text())
_notes=_json.loads(_Path(_os.environ['VISUAL_NOTES']).read_text())
_paths={e['name']:e['path'] for e in _manifest if e['mode']=='visuals'}
for _line in _notes:
 if ': /World/' in _line and ', faces=' in _line:
  _name,_rest=_line.split(': ',1); _paths[_name]=_rest.split(', faces=',1)[0]
_rows=[]
for _name,_path in _paths.items():
 _p=stage.GetPrimAtPath(_path); _r={'geom':_name,'path':_path}; _rows.append(_r)
 if not _p: _r['error']='invalid prim'; continue
 _mat,_rel=_Shade.MaterialBindingAPI(_p).ComputeBoundMaterial()
 if not _mat: _r['error']='no material binding'; continue
 _r['material']=str(_mat.GetPath())
 try:
  _shader,_output,_type=_mat.ComputeSurfaceSource('mdl')
  if not _shader: _shader,_output,_type=_mat.ComputeSurfaceSource()
  if not _shader: raise ValueError('no surface shader')
  _r['shader']=str(_shader.GetPath()); _r['inputs']={}
  for _i in _shader.GetInputs():
   _v=_i.Get(); _r['inputs'][str(_i.GetBaseName())]={'value':_v if isinstance(_v,(str,int,float,bool,type(None))) else list(_v) if hasattr(_v,'__iter__') else str(_v),'connected':bool(_i.HasConnectedSource())}
  _asset=_shader.GetPrim().GetAttribute('info:mdl:sourceAsset').Get()
  _r['mdl']=str(_asset.resolvedPath) if _asset else None
  _sub=_shader.GetPrim().GetAttribute('info:mdl:sourceAsset:subIdentifier'); _r['subidentifier']=str(_sub.Get()) if _sub else None
 except Exception as _e: _r['error']=repr(_e)
_Path(_os.environ['OUT'],'bindings.json').write_text(_json.dumps(_rows,indent=2))
