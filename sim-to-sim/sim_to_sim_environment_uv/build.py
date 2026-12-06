import os,json,hashlib,xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
import mujoco as mj
out=Path(os.environ['RESPONSE_DIR']); src=Path(os.environ['CANDIDATE']); geo=Path(os.environ['GEOMETRY_REPORT']); old=mj.MjModel.from_xml_path(str(src)); root=ET.parse(src).getroot(); asset=root.find('asset'); world=root.find('worldbody')
x=json.loads((geo/'source_geometry.json').read_text()); u=json.loads((geo/'isaac_render_inputs.json').read_text()); p={a['path']:a for a in u['prims']}
fmt=lambda a:' '.join(f'{float(v):.12g}' for v in np.asarray(a).ravel())
rows=[]
for name,path,matname,repeat in [('Top','/World/Environment/Table/TopWoodSurface','oak',[1,1]),('floor','/World/GroundPlane/CollisionMesh','turf',[100,100])]:
 r=x['meshes'][path]; v=np.asarray(r['points'],float); T=np.asarray(r['world_matrix_row_vector']); v=v@T[:3,:3]+T[3,:3]; uv=np.asarray(r['uv']['flattened'],float); assert len(v)==len(uv)==4 and r['face_indices']==[0,1,2,3]
 if name=='floor':
  a=p['/World/Environment/Looks/ArtificialTurf/UVTransform']['attributes']; repeat=a['inputs:scale']['value']; assert a['inputs:rotation']['value']==0 and a['inputs:translation']['value']==[0,0]
 # Non-colliding thin closed visual mesh, exact top face, lower face is auxiliary.
 bottom=v.copy(); bottom[:,2]-=.00001; vv=np.vstack([v,bottom]); uu=np.vstack([uv,uv])*repeat
 faces=[[0,1,2],[0,2,3],[4,6,5],[4,7,6],[0,4,5],[0,5,1],[1,5,6],[1,6,2],[2,6,7],[2,7,3],[3,7,4],[3,4,0]]
 meshname='source_uv_'+name; file=out/(meshname+'.obj'); center=vv.mean(0)
 with file.open('w') as f:
  for a in vv-center:f.write('v '+fmt(a)+'\n')
  for a in uu:f.write('vt '+fmt(a)+'\n')
  for tri in faces:f.write('f '+' '.join(f'{i+1}/{i+1}' for i in tri)+'\n')
 ET.SubElement(asset,'mesh',name=meshname,file=str(file))
 mat=asset.find(f"material[@name='{matname}']"); newmat=ET.SubElement(asset,'material',dict(mat.attrib));newmat.set('name',meshname);newmat.set('texrepeat','1 1');newmat.set('texuniform','false')
 ET.SubElement(world,'geom',name=meshname,type='mesh',mesh=meshname,material=meshname,pos=fmt(center),contype='0',conaffinity='0',density='0',group='0')
 if name=='floor':
  g=world.find("geom[@name='floor']");g.attrib.pop('material',None);g.set('rgba','0 0 0 0')
 rows.append({'name':name,'world_top_vertices':v.tolist(),'source_uv':uv.tolist(),'repeat':repeat,'obj_uv':uu[:4].tolist(),'auxiliary_thickness_m':.00001,'status':'EXPLICIT_UV_CANDIDATE_NOT_RENDER_VERIFIED'})
model=out/'environment_uv_candidate.xml';ET.ElementTree(root).write(model,encoding='utf-8');m=mj.MjModel.from_xml_path(str(model));d=mj.MjData(m);mj.mj_forward(m,d)
# Existing geom indices may shift; new visual geoms must be excluded from all physics comparisons.
new_ids=[i for i in range(m.ngeom) if (mj.mj_id2name(m,mj.mjtObj.mjOBJ_GEOM,i) or '').startswith('source_uv_')]; keep=[i for i in range(m.ngeom) if i not in new_ids];assert len(keep)==old.ngeom and len(new_ids)==2
for key in ['geom_type','geom_bodyid','geom_pos','geom_quat','geom_size','geom_contype','geom_conaffinity','geom_friction','geom_margin','geom_gap','geom_solref','geom_solimp']:
 assert np.array_equal(getattr(old,key),getattr(m,key)[keep]),key
for key in ['body_mass','body_inertia','body_ipos','body_iquat','body_pos','body_quat','jnt_axis','jnt_range','actuator_gainprm','actuator_biasprm','actuator_ctrlrange','actuator_forcerange','cam_pos','cam_quat','cam_fovy']:
 assert np.array_equal(getattr(old,key),getattr(m,key)),key
assert old.opt.timestep==m.opt.timestep and np.array_equal(old.opt.gravity,m.opt.gravity)
for i in new_ids:assert m.geom_contype[i]==0 and m.geom_conaffinity[i]==0
collision=[]
for r in json.loads((out/'collision_source.json').read_text())['collision']:
 g=mj.mj_name2id(m,mj.mjtObj.mjOBJ_GEOM,r['name']); assert g>=0
 mid=int(m.geom_dataid[g]); a=int(m.mesh_vertadr[mid]); n=int(m.mesh_vertnum[mid]); v=m.mesh_vert[a:a+n]; R=d.geom_xmat[g].reshape(3,3); b=m.geom_bodyid[g]; B=d.xmat[b].reshape(3,3); v=(v@R.T+d.geom_xpos[g]-d.xpos[b])@B
 bounds=np.array([v.min(0),v.max(0)]);r['compiled_vertices']=n;r['compiled_body_bounds']=bounds.tolist();r['bounds_error_mm']=float(np.max(np.abs(bounds-np.asarray(r['bounds'])))*1000) if 'bounds' in r else None;collision.append(r)
for r,i in zip(rows,new_ids):
 mid=int(m.geom_dataid[i]);r['compiled_texcoord_count']=int(m.mesh_texcoordnum[mid]) if hasattr(m,'mesh_texcoordnum') else None
report={'physics_steps':0,'controller_unchanged':True,'existing_collision_parameters_unchanged':True,'uv':rows,'collision_source_comparison':collision,'static_friction':'UNRESOLVED_NO_VERIFIED_RUNTIME_VALUE','environment_approved':False,'model':str(model),'sha256':hashlib.sha256(model.read_bytes()).hexdigest()}
(out/'uv_report.json').write_text(json.dumps(report,indent=2));print(model)
