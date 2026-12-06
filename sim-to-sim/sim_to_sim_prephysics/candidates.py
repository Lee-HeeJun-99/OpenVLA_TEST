import os,json,copy,xml.etree.ElementTree as E
from pathlib import Path
from common import srgb_encode,KEY_SCALE,DOME_SCALE
from hashlib import sha256
import numpy as np
import mujoco as mj
out=Path(os.environ['OUT']); source=Path(os.environ['MODEL']); base=E.parse(source).getroot()
variants=('tint',)
# Only known source-derived visible RGB fields; leave alpha, textures, other parameters untouched.
def make(root,variant):
 changes=[]
 def encode(el,label):
  a=list(map(float,el.attrib['rgba'].split())); assert len(a)==4 and all(0<=v<=1 for v in a)
  b=[srgb_encode(v) for v in a[:3]]+[a[3]]; el.set('rgba',' '.join(format(v,'.17g') for v in b)); changes.append(dict(field=label,old=a,new=b))
 if variant!='baseline':
  mats=[x for x in root.findall('./asset/material') if x.get('name','').startswith('source_robot_')]; assert len(mats)==36,len(mats)
  for m in mats: assert not m.get('texture'); encode(m,m.get('name'))
  # Source display colors: same linear-input hypothesis, not independent BRDF certification.
  legs=[x for x in root.findall('.//geom') if x.get('name','').startswith('Leg')]; assert len(legs)==4
  for g in legs: encode(g,g.get('name'))
  for n in ('Cube_7cm','YellowCube','BlueCube'):
   b=root.find(f'.//body[@name="{n}"]'); assert b is not None,n
   gs=[g for g in b.findall('geom') if g.get('rgba')]; assert len(gs)==1,n; encode(gs[0],n)
 if variant in ('tint','light'):
  for n in ('oak','turf','source_uv_Top','source_uv_floor'):
   m=root.find(f'./asset/material[@name="{n}"]'); assert m is not None and m.get('texture'); encode(m,n)
 if variant=='light':
  keys=[l for l in root.findall('.//light') if l.get('directional')=='true']; assert len(keys)==1
  dome=root.find('.//light[@name="source_dome"]'); assert dome is not None
  for l,v,k in ((keys[0],1985.,KEY_SCALE),(dome,555.,DOME_SCALE)):
   assert float(l.get('intensity'))==v; l.set('intensity',str(v*k)); changes.append(dict(field=l.get('name','Key')+'.intensity',old=v,new=v*k,scale=k))
 return changes
# Verify only approved attribute changes by reversing each permitted difference and comparing complete XML tree.
def verify(a,b):
 for x,y in zip(a.iter(),b.iter()):
  assert x.tag==y.tag and len(x)==len(y) and set(x.attrib)==set(y.attrib)
  for k,v in x.attrib.items():
   if y.get(k)!=v:
    assert (k=='rgba' and x.tag in ('material','geom')) or (k=='intensity' and x.tag=='light'),(x.tag,k)
    y.set(k,v)
 assert E.tostring(a)==E.tostring(b)
models={}; audit={}; ref=mj.MjModel.from_xml_path(str(source))
fields=('body_mass','body_inertia','body_ipos','body_iquat','geom_size','geom_pos','geom_quat','geom_friction','geom_solref','geom_solimp','geom_margin','geom_gap','geom_contype','geom_conaffinity','jnt_pos','jnt_axis','jnt_range','dof_damping','dof_armature','dof_frictionloss','actuator_gainprm','actuator_biasprm','actuator_ctrlrange','key_qpos','key_qvel','key_ctrl','cam_pos','cam_quat','cam_fovy')
fields=fields+('body_pos','body_quat','body_parentid','body_jntnum','body_geomnum','geom_bodyid','geom_type','geom_dataid','geom_condim','geom_priority','geom_solmix','mesh_vert','mesh_face','mesh_pos','mesh_quat','jnt_type','jnt_bodyid','jnt_limited','jnt_qposadr','jnt_dofadr','jnt_stiffness','actuator_trnid','actuator_trntype','actuator_gear','actuator_forcerange','actuator_forcelimited','cam_bodyid','cam_intrinsic','cam_sensorsize','cam_resolution','qpos0','key_act','eq_data','pair_friction','pair_solref','pair_solimp','exclude_signature')
for variant in variants:
 r=copy.deepcopy(base); audit[variant]=make(r,variant); verify(base,copy.deepcopy(r)); p=out/f'{variant}.xml'; E.ElementTree(r).write(p,encoding='utf-8'); m=mj.MjModel.from_xml_path(str(p))
 for f in fields: assert np.array_equal(getattr(m,f),getattr(ref,f)),(variant,f)
 assert m.opt.timestep==ref.opt.timestep and np.array_equal(m.opt.gravity,ref.opt.gravity)
 for f in ('integrator','solver','iterations','tolerance','cone','jacobian','enableflags','disableflags','impratio','density','viscosity','wind'):
  assert np.array_equal(getattr(m.opt,f),getattr(ref.opt,f)),f
 assert sha256(p.read_bytes()).hexdigest()=='2aa6f4798cb28e46c8da37a8ac8385d737134ae582bcbb43a8918117a7ec426b','Tint XML differs from selected previous candidate' 
 models[variant]=str(p)
(out/'candidate_manifest.json').write_text(json.dumps(dict(models=models,changes=audit,checked_physical_fields=list(fields),source_sha256=sha256(source.read_bytes()).hexdigest(),status='DIAGNOSTIC_ONLY'),indent=2))
