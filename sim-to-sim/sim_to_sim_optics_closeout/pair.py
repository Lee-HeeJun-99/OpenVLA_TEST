import os,json,hashlib,xml.etree.ElementTree as ET,subprocess
from pathlib import Path
import numpy as np
import mujoco as mj
from PIL import Image
out=Path(os.environ['OUT']); model=Path(os.environ['MODEL']); m=mj.MjModel.from_xml_path(str(model)); d=mj.MjData(m)
def ident(k,n):
 i=mj.mj_name2id(m,k,n); assert i>=0,n; return i
J=mj.mjtObj.mjOBJ_JOINT; C=mj.mjtObj.mjOBJ_CAMERA; B=mj.mjtObj.mjOBJ_BODY
cfg=json.loads((out/'paired_states.json').read_text()); qa=m.jnt_qposadr[[ident(J,n) for n in cfg['names']]]; va=m.jnt_dofadr[[ident(J,n) for n in cfg['names']]]; cam=ident(C,'left_Camera'); home=ident(mj.mjtObj.mjOBJ_KEY,'home'); results=[]
for i,row in enumerate(cfg['rows']):
 for phase in ('pre','post'):
  s=row[phase]; mj.mj_resetDataKeyframe(m,d,home); d.qpos[qa]=s['qpos']; d.qvel[va]=s['qvel']
  for n,(p,q) in s['objects'].items():
   adr=m.jnt_qposadr[ident(J,n+'_free')]; d.qpos[adr:adr+7]=np.r_[p,np.asarray(q)/np.linalg.norm(q)]
  mj.mj_forward(m,d); T=np.asarray(s['camera_matrix']); R=d.cam_xmat[cam].reshape(3,3); angle=float(np.degrees(np.arccos(np.clip((np.trace(T[:3,:3].T@R)-1)/2,-1,1))))
  root=ET.parse(model); key=root.find(".//key[@name='home']"); key.set('qpos',' '.join(map(str,d.qpos))); key.set('qvel',' '.join(map(str,d.qvel))); xml=out/f'pair_{i}_{phase}.xml'; root.write(xml,encoding='utf-8'); png=out/f'pair_{i}_{phase}.png'
  with (out/f'pair_{i}_{phase}.log').open('w') as f: subprocess.run([os.environ['RENDER'],str(xml),str(png),'--backend=filament','--camera=left_Camera','--width=1280','--height=720','--key=home','--steps=0','--geomgroup=111000'],stdout=f,stderr=subprocess.STDOUT,check=True,timeout=180)
  a=np.asarray(Image.open(out/f'isaac_{i}.png').convert('RGB')); b=np.asarray(Image.open(png).convert('RGB')); w=np.array([.2126,.7152,.0722]); results.append(dict(frame=i,phase=phase,camera_position_error_m=float(np.linalg.norm(T[:3,3]-d.cam_xpos[cam])),camera_rotation_error_deg=angle,isaac_luma=float((a@w).mean()),mujoco_luma=float((b@w).mean()),rgb_mae=float(np.abs(a.astype(float)-b).mean()/255)))
(out/'pair_summary.json').write_text(json.dumps(results,indent=2))
