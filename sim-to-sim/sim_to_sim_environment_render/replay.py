import os,json,math
from pathlib import Path
import numpy as np
import mujoco as mj
from PIL import Image
out=Path(os.environ['RESPONSE_DIR']); images=Path(os.environ['PAIR_IMAGES']); (images/'mujoco').mkdir(exist_ok=True)
r=json.loads((out/'snapshots.json').read_text()); assert 1<=len(r['snapshots'])<=5
m=mj.MjModel.from_xml_path(os.environ['CANDIDATE']); d=mj.MjData(m)
def ident(kind,n):
 i=mj.mj_name2id(m,kind,n); assert i>=0,n; return i
J=mj.mjtObj.mjOBJ_JOINT; B=mj.mjtObj.mjOBJ_BODY; G=mj.mjtObj.mjOBJ_GEOM; C=mj.mjtObj.mjOBJ_CAMERA; S=mj.mjtObj.mjOBJ_SITE
base=ident(B,'base'); assert m.body_parentid[base]==0 and m.body_jntnum[base]==0
qa=m.jnt_qposadr[[ident(J,n) for n in r['names']]]
def quat(R):
 q=np.zeros(4); mj.mju_mat2Quat(q,np.ascontiguousarray(R).ravel()); return q
def pose(T):
 T=np.asarray(T); R=T[:3,:3]; scale=np.linalg.norm(R,axis=0); R=R/scale; assert np.allclose(R.T@R,np.eye(3),atol=1e-5) and np.linalg.det(R)>0
 return T[:3,3],R,scale
def err(p,R,T):
 x,A,_=pose(T); return dict(position_mm=float(np.linalg.norm(p-x)*1000),rotation_deg=float(np.degrees(np.arccos(np.clip((np.trace(R.T@A)-1)/2,-1,1)))))
def metrics(a,b):
 a=a.astype(float)/255;b=b.astype(float)/255; e=a-b; mse=float(np.mean(e*e)); return dict(mae=float(np.abs(e).mean()),mae_rgb=np.abs(e).mean(axis=(0,1)).tolist(),rmse=math.sqrt(mse),psnr_db=-10*math.log10(mse) if mse else None,mean_rgb_isaac=a.mean(axis=(0,1)).tolist(),mean_rgb_mujoco=b.mean(axis=(0,1)).tolist(),exact_pixel_fraction=float(np.mean(np.all(e==0,axis=2))))
base_pos=m.body_pos[base].copy(); base_quat=m.body_quat[base].copy()
rows=[]
with mj.Renderer(m,height=720,width=1280) as renderer:
 for s in r['snapshots']:
  m.body_pos[base]=base_pos; m.body_quat[base]=base_quat
  mj.mj_resetData(m,d); d.qpos[qa]=s['qpos']; d.qvel[:]=0
  for n,(p,q) in s['objects'].items():
   j=ident(J,n+'_free'); a=m.jnt_qposadr[j]; d.qpos[a:a+7]=np.r_[p,q]
  mj.mj_forward(m,d); raw=err(d.xpos[base],d.xmat[base].reshape(3,3),s['matrices']['base'])
  p,R,_=pose(s['matrices']['base']); m.body_pos[base]=p; m.body_quat[base]=quat(R)
  # Static table remains unchanged; explicitly measure mismatch rather than silently moving it.
  mj.mj_forward(m,d)
  row=dict(phase=s['phase'],time=s['time'],capture_quality=s.get('capture_quality'),base_before=raw,base_after=err(d.xpos[base],d.xmat[base].reshape(3,3),s['matrices']['base']),objects={},table={},cameras={})
  for n,(p,q) in s['objects'].items():
   i=ident(B,n); R=np.zeros(9); mj.mju_quat2Mat(R,np.asarray(q)); T=np.eye(4);T[:3,:3]=R.reshape(3,3);T[:3,3]=p;row['objects'][n]=err(d.xpos[i],d.xmat[i].reshape(3,3),T)
  for n,T in s['matrices'].items():
   if n in ('base','tool0','left_Camera','right_Camera'): continue
   i=ident(G,n);row['table'][n]=err(d.geom_xpos[i],d.geom_xmat[i].reshape(3,3),T)
  i=ident(S,'tool0');row['tool0']=err(d.site_xpos[i],d.site_xmat[i].reshape(3,3),s['matrices']['tool0'])
  for n in ('left_Camera','right_Camera'):
   i=ident(C,n); renderer.update_scene(d,camera=n); rgb=renderer.render().copy(); path=s['images'][n]; Image.fromarray(rgb).save(images/'mujoco'/path); ref=np.asarray(Image.open(images/'isaac'/path).convert('RGB')); assert ref.shape==rgb.shape
   row['cameras'][n]=dict(pose=err(d.cam_xpos[i],d.cam_xmat[i].reshape(3,3),s['matrices'][n]),rgb=metrics(ref,rgb),same_image_control=metrics(ref,ref),fovy_deg=float(m.cam_fovy[i]))
   renderer.enable_segmentation_rendering(); renderer.update_scene(d,camera=n); seg=renderer.render().copy(); renderer.disable_segmentation_rendering()
   counts={}
   for name in ('source_uv_Top','source_uv_floor','Top','floor'):
    gid=ident(G,name); counts[name]=int(np.sum((seg[:,:,0]==gid)&(seg[:,:,1]==int(G))))
   row['cameras'][n]['visible_geom_pixels']=counts
   np.save(images/'mujoco'/(Path(path).stem+'_seg.npy'),seg)
  rows.append(row)
(out/'replay.json').write_text(json.dumps(dict(note='Static replay, zero physics steps. Base applied per snapshot; no permanent model change. Native renderer RGB; no color fitting. Table pose audited, not altered. Same-image control tests metric code only.',complete=len(rows)==5,samples=rows),indent=2,allow_nan=False))
