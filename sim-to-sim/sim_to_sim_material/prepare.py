import os,json,copy,hashlib,xml.etree.ElementTree as ET
from pathlib import Path
import mujoco as mj
import numpy as np
out=Path(os.environ['OUT']); src=Path(os.environ['SOURCE']); source=json.loads(Path(os.environ['ISAAC_MATERIAL']).read_text()); root=ET.parse(src).getroot(); m=mj.MjModel.from_xml_path(str(src))
assert mj.__version__=='3.15.0'
prims={x['path']:x for x in source['prims']}
def val(x,k,default=None): return x['attributes'].get(k,{}).get('value',default)
def sha(p): return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def fmt(v): return ' '.join(str(float(x)) for x in v)
report={'source':str(src),'source_sha256':sha(src),'physics_steps':0,'surfaces':{},'robot_shaders':[],'unbound_objects':[],'cases':{},'limitations':['source_tint lighting remains provisional','UsdPreviewSurface default metallic workflow uses IOR, not specularColor; Filament equivalence unverified','OmniPBR unauthored defaults not resolved','texture sampling color-space equivalence not proven','no RGB fitting']}
base=copy.deepcopy(root)
for usd,names in [('TableLightOak',['oak','source_uv_Top']),('ArtificialTurf',['turf','source_uv_floor'])]:
 prefix='/World/Environment/Looks/'+usd; shader=prims[prefix+'/PreviewSurface']; tex=prims[prefix+'/Albedo']; scale=val(tex,'inputs:scale'); f=val(tex,'inputs:file'); workflow=val(shader,'inputs:useSpecularWorkflow',0); rough=val(shader,'inputs:roughness'); metal=val(shader,'inputs:metallic')
 row={'shader':shader,'texture':tex,'workflow':workflow,'workflow_basis':'authored' if 'inputs:useSpecularWorkflow' in shader['attributes'] else 'USD specification default','ior':val(shader,'inputs:ior',1.5),'target_materials':{},'source_texture_sha256':f['sha256']}; report['surfaces'][usd]=row
 for name in names:
  a=base.find(f"asset/material[@name='{name}']"); assert a is not None
  t=base.find(f"asset/texture[@name='{a.get('texture')}']"); assert t is not None
  actual=sha(t.get('file')); assert actual==f['sha256'],name
  before=dict(a.attrib); a.set('roughness',str(rough)); a.set('metallic',str(metal)); a.set('rgba',fmt(scale)); row['target_materials'][name]={'before':before,'after':dict(a.attrib),'texture_sha256':actual,'specular_status':'UNCHANGED_UNMAPPED'}
for x in source['prims']:
 if x['type']=='Shader' and x['path'].startswith('/World/a0509/'):
  report['robot_shaders'].append({'path':x['path'],'attributes':x['attributes'],'roughness_status':'AUTHORED' if 'inputs:reflection_roughness_constant' in x['attributes'] else 'DEFAULT_UNRESOLVED','metallic_status':'AUTHORED' if 'inputs:metallic_constant' in x['attributes'] else 'DEFAULT_UNRESOLVED'})
 if x['type']=='Cube' and not x.get('bound_material'):
  report['unbound_objects'].append({'path':x['path'],'displayColor':val(x,'primvars:displayColor'),'displayOpacity':val(x,'primvars:displayOpacity'),'status':'DISPLAY_COLOR_ONLY'})
report['bindings']=[{'path':x['path'],'material':x.get('bound_material')} for x in source['prims'] if x.get('bound_material')]
report['compiled_geoms']=[{'name':mj.mj_id2name(m,mj.mjtObj.mjOBJ_GEOM,i),'rgba':m.geom_rgba[i].tolist(),'material_id':int(m.geom_matid[i]),'group':int(m.geom_group[i])} for i in range(m.ngeom)]
for case in ('baseline','candidate','specular_zero','specular_one'):
 r=copy.deepcopy(root if case=='baseline' else base)
 if case.startswith('specular_'):
  for a in r.findall('asset/material'):
   if a.get('name') in ('oak','turf','source_uv_Top','source_uv_floor'): a.set('specular','0' if case.endswith('zero') else '1')
 path=out/(case+'.xml'); ET.ElementTree(r).write(path,encoding='utf-8'); c=mj.MjModel.from_xml_path(str(path))
 for n in ('body_mass','body_inertia','body_ipos','body_iquat','body_pos','body_quat','jnt_range','jnt_axis','geom_friction','geom_contype','geom_conaffinity','geom_pos','geom_quat','geom_size','geom_group','geom_rgba','geom_matid','actuator_gainprm','actuator_biasprm','actuator_ctrlrange','cam_pos','cam_quat','cam_fovy','key_qpos','key_ctrl','light_intensity','light_pos','light_dir','tex_data'):
  assert np.array_equal(getattr(c,n),getattr(m,n)),(case,n)
 assert c.opt.timestep==m.opt.timestep
 report['cases'][case]={'status':'READY','mat_rgba':c.mat_rgba.tolist(),'mat_roughness':c.mat_roughness.tolist(),'mat_metallic':c.mat_metallic.tolist(),'mat_specular':c.mat_specular.tolist()}
(out/'material_report.json').write_text(json.dumps(report,indent=2))
