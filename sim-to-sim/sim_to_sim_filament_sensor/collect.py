import os,json,hashlib,time,subprocess,xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
import mujoco as mj
from PIL import Image
out=Path(os.environ['OUT']); src=Path(os.environ['SOURCE']); ref=Path(os.environ['REFERENCE']); render=os.environ['RENDER']
read=lambda n:json.loads((ref/n).read_text())
r=read('isaac_frames.json'); cfg=read('isaac_config.json'); commands={x['tick']:x['command'] for x in read('isaac_history.json')}; assert len(r)==100
m=mj.MjModel.from_xml_path(str(src)); d=mj.MjData(m)
def ident(kind,n):
 i=mj.mj_name2id(m,kind,n); assert i>=0,n; return i
J=mj.mjtObj.mjOBJ_JOINT; B=mj.mjtObj.mjOBJ_BODY; A=mj.mjtObj.mjOBJ_ACTUATOR; C=mj.mjtObj.mjOBJ_CAMERA; S=mj.mjtObj.mjOBJ_SITE
js=[ident(J,n) for n in cfg['names']]; qa=m.jnt_qposadr[js]; va=m.jnt_dofadr[js]; acts=[ident(A,n+'_position') for n in cfg['names']]; cam=ident(C,'left_Camera'); ee=ident(S,'tool0'); bodies={n:ident(B,n) for n in r[0]['state']['objects']}
m.opt.timestep=1/600; initial=r[0]['state']; d.qpos[qa]=initial['qpos']; d.qvel[va]=initial['qvel']; d.ctrl[acts]=r[0]['command']
for n,(p,q) in initial['objects'].items():
 j=ident(J,n+'_free'); a=m.jnt_qposadr[j]; q=np.array(q); d.qpos[a:a+7]=np.r_[p,q/np.linalg.norm(q)]
mj.mj_forward(m,d)
point=d.cam_xpos[cam]+d.cam_xmat[cam].reshape(3,3)@np.array([0.,0.,-.45])
if np.all(m.cam_sensorsize[cam]>0) and np.all(m.cam_intrinsic[cam,:2]>0):
 sx,sy=m.cam_sensorsize[cam]; fx,fy,px,py=m.cam_intrinsic[cam]; K=np.array([[fx/sx*1280,0,640+px/sx*1280],[0,fy/sy*720,360-py/sy*720],[0,0,1]])
else:
 f=360/np.tan(np.deg2rad(m.cam_fovy[cam])/2); K=np.array([[f,0,640],[0,f,360],[0,0,1]])
def mat(p,R):
 T=np.eye(4); T[:3,:3]=np.asarray(R).reshape(3,3); T[:3,3]=p; return T.tolist()
def project():
 v=d.cam_xmat[cam].reshape(3,3).T@(point-d.cam_xpos[cam]); assert v[2]<0
 return [float(K[0,0]*v[0]/-v[2]+K[0,2]),float(-K[1,1]*v[1]/-v[2]+K[1,2])]
def vec(x):return ' '.join(format(float(v),'.17g') for v in np.ravel(x))
root=ET.parse(src).getroot(); keyset=root.find('keyframe')
if keyset is None:keyset=ET.SubElement(root,'keyframe')
key=ET.SubElement(keyset,'key',name='sensor_snapshot'); asset=root.find('asset'); ET.SubElement(asset,'material',name='sensor_marker_mat',rgba='1 0 1 1',emission='1',roughness='1',metallic='0')
ET.SubElement(root.find('worldbody'),'geom',name='sensor_marker',type='sphere',size='.015',pos=vec(point),material='sensor_marker_mat',contype='0',conaffinity='0',group='2')
xml=out/'snapshot.xml'; (out/'rgb').mkdir(); rows=[]
(out/'config.json').write_text(json.dumps(dict(source=str(src),K=K.tolist(),marker_world=point.tolist(),physics_hz=600,sensor_hz=10,reference=str(ref),method='one CLI process per snapshot, zero render physics steps',object_initial_velocity_assumed_zero=True),indent=2))
try:
 for k in range(100):
  if k:
   for j in range(6):
    d.ctrl[acts]=commands[r[k-1]['tick']+j+1]
    for _ in range(10):mj.mj_step(m,d)
  mj.mj_forward(m,d); assert np.isfinite(d.qpos).all() and np.isfinite(d.qvel).all()
  key.attrib.update(time=str(d.time),qpos=vec(d.qpos),qvel=vec(d.qvel),ctrl=vec(d.ctrl))
  if m.na:key.set('act',vec(d.act))
  if m.nmocap:key.set('mpos',vec(d.mocap_pos));key.set('mquat',vec(d.mocap_quat))
  ET.ElementTree(root).write(xml,encoding='utf-8')
  # Check serialized key and camera pose on first and last samples, no integration.
  if k in (0,99):
   sm=mj.MjModel.from_xml_path(str(xml)); sd=mj.MjData(sm); ki=mj.mj_name2id(sm,mj.mjtObj.mjOBJ_KEY,'sensor_snapshot'); mj.mj_resetDataKeyframe(sm,sd,ki); mj.mj_forward(sm,sd)
   assert np.allclose(sd.qpos,d.qpos,atol=1e-12,rtol=0) and np.allclose(sd.cam_xpos[cam],d.cam_xpos[cam],atol=1e-10,rtol=0) and np.allclose(sd.cam_xmat[cam],d.cam_xmat[cam],atol=1e-10,rtol=0)
  img=out/'rgb'/f'{k:03d}.png'; start=time.perf_counter()
  with (out/'render.log').open('a') as log:
   log.write(f'\nFRAME {k}\n');log.flush(); subprocess.run([render,str(xml),str(img),'--backend=filament','--camera=left_Camera','--width=1280','--height=720','--key=sensor_snapshot','--steps=0','--geomgroup=111000'],stdout=log,stderr=subprocess.STDOUT,timeout=180,check=True)
  elapsed=time.perf_counter()-start; a=np.asarray(Image.open(img).convert('RGB'),dtype=np.int16); assert a.shape==(720,1280,3)
  # Global color detection; no expected-position ROI that could hide lag.
  mask=(a[:,:,0]-a[:,:,1]>25)&(a[:,:,2]-a[:,:,1]>25); y,x=np.where(mask); obs=[float(np.median(x)),float(np.median(y))] if len(x)>=20 else None; pred=project()
  rows.append(dict(frame_id=k,time=float(d.time),target_time=k/10,reference_time=r[k]['time'],qpos=d.qpos.tolist(),qvel=d.qvel.tolist(),ctrl=d.ctrl.tolist(),camera_matrix=mat(d.cam_xpos[cam],d.cam_xmat[cam]),ee_matrix=mat(d.site_xpos[ee],d.site_xmat[ee]),objects={n:[d.xpos[b].tolist(),d.xquat[b].tolist()] for n,b in bodies.items()},expected=pred,observed=obs,marker_pixels=len(x),error_px=float(np.linalg.norm(np.array(obs)-pred)) if obs else None,render_wall_s=elapsed,sha256=hashlib.sha256(a.tobytes()).hexdigest(),warnings=sum(int(w.number) for w in d.warning)))
  print('frame',k,'render seconds',round(elapsed,3),'projection',rows[-1]['error_px'],flush=True)
  (out/'frames.json').write_text(json.dumps(rows,allow_nan=False))
finally:
 t=np.array([x['time'] for x in rows]); errors=[x['error_px'] for x in rows if x['error_px'] is not None]; wall=np.array([x['render_wall_s'] for x in rows]); lags=[]
 for lag in range(-2,3):
  # Same common sample support for each lag.
  e=[np.linalg.norm(np.array(rows[i]['observed'])-rows[i-lag]['expected']) for i in range(2,len(rows)-2) if rows[i]['observed'] is not None]; lags.append(dict(lag_frames=lag,count=len(e),rmse_px=float(np.sqrt(np.mean(np.square(e)))) if e else None))
 summary=dict(frames=len(rows),visible=len(errors),projection_rmse_px=float(np.sqrt(np.mean(np.square(errors)))) if errors else None,projection_max_px=max(errors) if errors else None,max_schedule_error_s=float(np.max(np.abs(t-np.arange(len(t))/10))) if len(t) else None,max_reference_clock_error_s=max((abs(x['time']-x['reference_time']) for x in rows),default=None),render_wall_mean_s=float(wall.mean()) if len(wall) else None,render_wall_p95_s=float(np.percentile(wall,95)) if len(wall) else None,render_wall_total_s=float(wall.sum()),unique_rgb=len({x['sha256'] for x in rows}),lag_scan=lags,clock_pass=len(rows)==100 and bool(np.max(np.abs(t-np.arange(len(t))/10))<=.001),notes=['Offline snapshot replay; not a persistent renderer or real-time 10Hz proof.','Marker threshold may fail with dark PBR; inspect images before concluding latency.','100 samples at 0 through 9.9 seconds.','No controller gains changed.'])
 (out/'summary.json').write_text(json.dumps(summary,indent=2));print(json.dumps(summary,indent=2))
