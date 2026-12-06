import os,json,hashlib,xml.etree.ElementTree as E
from pathlib import Path
import numpy as np
import mujoco as mj
out=Path(os.environ['OUT']); src=Path(os.environ['SOURCE']); root=E.parse(src).getroot(); old=mj.MjModel.from_xml_path(str(src))
# Keep physical box (including side faces), hide it only in diagnostic render via geom group.
# Top face of the explicit UV mesh lies 0.05 mm above the collision box. Retain side appearance.
report={'source':str(src),'source_sha256':hashlib.sha256(src.read_bytes()).hexdigest(),'physics_steps':0,'model_modified':False,'lights':[],'materials':[],'uv':[],'limitations':['Classic renderer photometric intensity and PBR equivalence not established.','Static surface friction not verified; no arbitrary changes.','UV render inspection does not prove identical sampling or color-space conversion.']}
for i in range(old.nlight):
 r={'id':i}
 for key in ['light_pos','light_dir','light_diffuse','light_ambient','light_specular','light_intensity','light_castshadow']:
  if hasattr(old,key):r[key]=np.asarray(getattr(old,key)[i]).tolist()
 report['lights'].append(r)
for i in range(old.nmat):
 r={'name':mj.mj_id2name(old,mj.mjtObj.mjOBJ_MATERIAL,i)}
 for key in ['mat_rgba','mat_texrepeat','mat_texid','mat_roughness','mat_metallic','mat_specular','mat_shininess','mat_emission']:
  if hasattr(old,key):r[key]=np.asarray(getattr(old,key)[i]).tolist()
 report['materials'].append(r)
for n in ['source_uv_Top','source_uv_floor']:
 gid=mj.mj_name2id(old,mj.mjtObj.mjOBJ_GEOM,n); assert gid>=0
 mid=int(old.geom_dataid[gid]); a=int(old.mesh_texcoordadr[mid]); count=int(old.mesh_texcoordnum[mid]); uv=old.mesh_texcoord[a:a+count]; assert count==8 and not old.geom_contype[gid] and not old.geom_conaffinity[gid]
 mat=int(old.geom_matid[gid]); report['uv'].append({'name':n,'compiled_uv':uv.tolist(),'material':report['materials'][mat],'geom_id':gid})
report['headlight_active']=int(old.vis.headlight.active)
(out/'render_inputs.json').write_text(json.dumps(report,indent=2))
