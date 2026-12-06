import os,json,hashlib
from pathlib import Path
import mujoco as mj
import numpy as np
from PIL import Image
out=Path(os.environ['RESPONSE_DIR']); src=Path(os.environ['SOURCE']); m=mj.MjModel.from_xml_path(str(src)); d=mj.MjData(m)
r=json.loads(Path(os.environ['SNAPSHOTS']).read_text()); s=next(x for x in r['snapshots'] if x['phase']=='approach')
def ident(k,n):
 i=mj.mj_name2id(m,k,n); assert i>=0,n; return i
J=mj.mjtObj.mjOBJ_JOINT; B=mj.mjtObj.mjOBJ_BODY
mj.mj_resetData(m,d); d.qpos[m.jnt_qposadr[[ident(J,n) for n in r['names']]]]=s['qpos']
for n,(p,q) in s['objects'].items():
 a=m.jnt_qposadr[ident(J,n+'_free')]; d.qpos[a:a+7]=np.r_[p,q]
b=ident(B,'base'); T=np.asarray(s['matrices']['base']); R=T[:3,:3]; R=R/np.linalg.norm(R,axis=0); q=np.zeros(4); mj.mju_mat2Quat(q,np.ascontiguousarray(R).ravel()); m.body_pos[b]=T[:3,3]; m.body_quat[b]=q
mj.mj_forward(m,d)
report={'version':mj.__version__,'source_sha256':hashlib.sha256(src.read_bytes()).hexdigest(),'physics_steps':0,'source_modified':False,'tests':{},'static_geoms':[]}
for i in range(m.ngeom):
 if m.geom_bodyid[i]==0 and (m.geom_contype[i] or m.geom_conaffinity[i]):
  report['static_geoms'].append({'name':mj.mj_id2name(m,mj.mjtObj.mjOBJ_GEOM,i),'friction':m.geom_friction[i].tolist(),'margin':float(m.geom_margin[i]),'gap':float(m.geom_gap[i])})
def render():
 with mj.Renderer(m,height=720,width=1280) as ren:
  ren.update_scene(d,camera='left_Camera'); return ren.render().copy()
a=render(); Image.fromarray(a).save(out/'baseline.png')
for name,value in [('light_intensity',0.),('mat_roughness',0.),('mat_metallic',1.),('light_diffuse',0.),('light_ambient',0.),('mat_specular',0.),('mat_rgba',0.5)]:
 if not hasattr(m,name): report['tests'][name]={'unsupported':True}; continue
 arr=getattr(m,name); old=arr.copy()
 try:
  if name=='mat_rgba': arr[:,:3]=value
  else: arr[:]=value
  changed=render(); e=np.abs(changed.astype(float)-a.astype(float)); report['tests'][name]={'probe_value':value,'mae':float(e.mean()/255),'changed_pixel_fraction':float(np.any(e>0,axis=2).mean())}; Image.fromarray(changed).save(out/(name+'.png'))
 except Exception as ex: report['tests'][name]={'error':repr(ex)}
 finally: arr[:]=old
repeat=render(); report['repeat_mae']=float(np.abs(repeat.astype(float)-a.astype(float)).mean()/255)
(out/'render_probe.json').write_text(json.dumps(report,indent=2))
