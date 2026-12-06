import os,json,hashlib,xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
import mujoco as mj
out=Path(os.environ['RESPONSE_DIR']); src=Path(os.environ['CANDIDATE']); root=ET.parse(src).getroot()
x=json.loads((out/'isaac_render_inputs.json').read_text()); phys=json.loads((out/'runtime_contact.json').read_text())
prims={p['path']:p for p in x['prims']}; sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest(); fmt=lambda v:' '.join(str(float(a)) for a in v)
def val(p,k):return prims[p]['attributes'][k]['value']
rows=[]
def row(item,status,reference=None,applied=None,note=''):
 rows.append(dict(item=item,status=status,reference=reference,applied=applied,note=note))
old=mj.MjModel.from_xml_path(str(src)); asset=root.find('asset'); world=root.find('worldbody')
for name,look,geom in [('oak','TableLightOak','Top'),('turf','ArtificialTurf','floor')]:
 p='/World/Environment/Looks/'+look; tex=asset.find(f"texture[@name='{name}']"); mat=asset.find(f"material[@name='{name}']"); ref=val(p+'/Albedo','inputs:file'); actual=sha(src.parent/tex.get('file')); assert actual==ref['sha256'],name
 row(name+' texture SHA256','EXACT',ref['sha256'],actual)
 scale=val(p+'/Albedo','inputs:scale'); mat.set('rgba',fmt(scale)); world.find(f"geom[@name='{geom}']").attrib.pop('rgba',None); row(name+' texture scale','STORED',scale,scale,'native texture modulation and sRGB decoding not certified')
 for attr in ['roughness','metallic']:
  v=val(p+'/PreviewSurface','inputs:'+attr); mat.set(attr,str(v)); row(name+' '+attr,'STORED_NOT_NATIVE_EQUIVALENT',v,v,'PBR attribute; classic renderer does not reproduce USD shader')
 row(name+' specularColor','UNMAPPED',val(p+'/PreviewSurface','inputs:specularColor'),mat.get('specular'),'scalar Phong versus USD shader color')
 uv=val(p+'/UVTransform','inputs:scale') if p+'/UVTransform' in prims else [1,1]; mat.set('texrepeat',fmt(uv)); row(name+' UV repeat','STORED',uv,uv,'primitive UV coordinates and sampling still require comparison')
for name,path in [('BlueCube','/World/Environment/Objects/BlueCube'),('YellowCube','/World/Environment/Objects/YellowCube'),('Cube_7cm','/World/Cube_7cm')]:
 g=root.find(f".//body[@name='{name}']/geom"); rgb=val(path,'primvars:displayColor')[0]; g.set('rgba',fmt(rgb+[1])); row(name+' RGB','EXACT',rgb,rgb)
key='/World/Environment/Lighting/KeyLight'; fill='/World/Environment/Lighting/FillLight'; light=world.find('light'); k=np.array(val(key,'inputs:color')); f=np.array(val(fill,'inputs:color')); ki=val(key,'inputs:intensity'); fi=val(fill,'inputs:intensity'); ke=val(key,'inputs:exposure'); fe=val(fill,'inputs:exposure'); direction=-np.array(prims[key]['world_matrix_row_vector'])[2,:3]; direction/=np.linalg.norm(direction)
light.set('diffuse',fmt(k));light.set('dir',fmt(direction));light.set('intensity',str(ki)); light.set('ambient',fmt(f*(fi*2**fe)/(ki*2**ke))); row('key light color and direction','EXACT',{'color':k.tolist(),'direction':direction.tolist()},{'color':k.tolist(),'direction':direction.tolist()});row('key intensity','STORED_NOT_NATIVE_EQUIVALENT',ki,ki,'raw source number stored; units and native renderer not equivalent');row('fill DomeLight','APPROXIMATION',{'intensity':fi,'color':f.tolist(),'exposure':fe},light.get('ambient'),'existing ratio proxy retained, not physical equivalence');row('key angle and exposure','UNMAPPED',{'angle':val(key,'inputs:angle'),'exposure':ke},None);row('native skybox and Phong specular','UNMAPPED',None,{'skybox':ET.tostring(asset.find("texture[@name='sky']"),encoding='unicode'),'light_specular':old.light_specular.tolist()},'legacy native settings, not source-equivalent')
root.find('visual/headlight').set('active','0');row('headlight','EXACT','absent',False)
# Apply only body-uniform, actually measured friction; leave unverified static surfaces unchanged.
for b in root.iter('body'):
 name=b.get('name'); paths=[p for p in phys['views'] if p.rsplit('/',1)[-1]==name]
 if len(paths)!=1:continue
 v=phys['views'][paths[0]]; a=np.asarray(v.get('get_material_properties',[]),float)
 if a.ndim!=3 or a.shape[0]!=1 or not np.allclose(a,a[0,0]) or not np.isclose(a[0,0,0],a[0,0,1]):
  row(name+' friction','UNVERIFIED',v.get('get_material_properties'),None);continue
 coeff=float(a[0,0,0]); applied=[]
 for g in b.findall('geom'):
  if int(g.get('contype','1'))==0:continue
  # lookup by geom order via XML traversal is avoided; preserve native torsional/rolling defaults from model
  gid=mj.mj_name2id(old,mj.mjtObj.mjOBJ_GEOM,g.get('name')) if g.get('name') else -1
  if gid<0:
   bid=mj.mj_name2id(old,mj.mjtObj.mjOBJ_BODY,name); ids=np.where(old.geom_bodyid==bid)[0]; ids=[i for i in ids if old.geom_contype[i]!=0]
   if len(ids)!=1:continue
   gid=ids[0]
  fr=old.geom_friction[gid].copy();fr[0]=coeff;g.set('friction',fmt(fr));applied.append(int(gid))
 row(name+' sliding friction','APPLIED' if applied else 'UNVERIFIED',coeff,{'coefficient':coeff,'geom_ids':applied},'static/dynamic source equal; torsional/rolling and contact law not equivalent')
 row(name+' contact/rest offsets','UNMAPPED',{'contact':v.get('get_contact_offsets'),'rest':v.get('get_rest_offsets')},None,'no contact-law equivalence asserted; no solver tuning')
 row(name+' mass / inertia runtime','MEASURED',{'mass':v.get('get_masses'),'inertia':v.get('get_inertias'),'com':v.get('get_coms')},None,'compare compiled data in environment.json')
row('static table/floor friction','UNVERIFIED',None,None,'static rigid-body tensor view not available in prior audit')
row('robot material subsets','UNVERIFIED',None,None,'source bindings included in Isaac dump; no output RGB fitting')
row('world base','UNVERIFIED',None,None,'runtime displacement is not a permanent coordinate calibration; pose data retained')
row('camera time sync','NOT_TESTED',None,None,'no simulation stepping in MuJoCo')
model=out/'environment_candidate.xml';ET.ElementTree(root).write(model,encoding='utf-8');m=mj.MjModel.from_xml_path(str(model));
# No controller or geometry changes allowed.
for attr in ['body_pos','body_quat','body_mass','body_inertia','body_ipos','body_iquat','jnt_axis','jnt_range','geom_pos','geom_quat','geom_size','geom_contype','geom_conaffinity','actuator_gainprm','actuator_biasprm','actuator_ctrlrange','actuator_forcerange','cam_pos','cam_quat','cam_fovy']:
 assert np.array_equal(getattr(m,attr),getattr(old,attr)),attr
assert m.opt.timestep==old.opt.timestep and np.array_equal(m.opt.gravity,old.opt.gravity)
for entry in rows:
 if entry['item'].endswith(' sliding friction') and entry['status']=='APPLIED':
  assert np.allclose(m.geom_friction[entry['applied']['geom_ids'],0],entry['reference'])
fields=['body_pos','body_quat','body_mass','body_inertia','body_ipos','body_iquat','jnt_axis','jnt_range','geom_pos','geom_quat','geom_size','geom_friction','geom_margin','geom_gap','geom_contype','geom_conaffinity','geom_rgba','geom_matid','mat_rgba','mat_texrepeat','mat_roughness','mat_metallic','light_intensity','light_dir','light_diffuse','light_ambient','cam_pos','cam_quat','cam_fovy']
compiled={a:getattr(m,a).tolist() for a in fields if hasattr(m,a)}
assert np.isclose(m.light_intensity[0],ki)
d=mj.MjData(m);mj.mj_forward(m,d)
report=dict(source_sha256=sha(src),candidate_sha256=sha(model),mujoco_version=mj.__version__,controller_unchanged=True,geometry_unchanged=True,physics_steps=0,rows=rows,compiled=compiled,names={k:[mj.mj_id2name(m,t,i) for i in range(n)] for k,t,n in [('body',mj.mjtObj.mjOBJ_BODY,m.nbody),('geom',mj.mjtObj.mjOBJ_GEOM,m.ngeom),('material',mj.mjtObj.mjOBJ_MATERIAL,m.nmat)]},world_body_pos=d.xpos.tolist(),world_body_quat=d.xquat.tolist(),gravity=m.opt.gravity.tolist(),timestep=m.opt.timestep,environment_approval=False)
(out/'environment.json').write_text(json.dumps(report,indent=2));print(model)
