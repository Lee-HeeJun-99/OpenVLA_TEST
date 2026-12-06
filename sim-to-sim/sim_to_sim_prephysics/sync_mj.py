"""Visual state-token diagnostic using the actual 60 Hz Tint integration states, in a separate non-colliding renderer copy."""
import os,json,math,time,hashlib,xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
import mujoco as mj
from scipy.ndimage import label,find_objects
from PIL import Image
from worker import Worker
root=Path(os.environ['OUT']); out=root/'sync_mujoco'; out.mkdir(exist_ok=True)
model=root/'tint.xml'; b=ET.parse(model); r=b.getroot(); m0=mj.MjModel.from_xml_path(str(model)); d0=mj.MjData(m0)
# Diagnostic marker changes ONLY the replay copy, not physics, final candidate, or controller.
mat=ET.SubElement(r.find('asset'),'material',name='s2s_sync_magenta',rgba='1 0 1 1',emission='1',roughness='1',metallic='0')
body=ET.SubElement(r.find('worldbody'),'body',name='s2s_sync_marker',pos='0 0 0'); ET.SubElement(body,'freejoint',name='s2s_sync_marker_free'); ET.SubElement(body,'inertial',pos='0 0 0',mass='.001',diaginertia='1e-8 1e-8 1e-8'); ET.SubElement(body,'geom',name='s2s_sync_marker_visual',type='sphere',size='.006',material='s2s_sync_magenta',contype='0',conaffinity='0',density='0',group='0')
for k in r.findall('./keyframe/key'):
    if k.get('qpos') is not None: k.set('qpos',k.get('qpos')+' 0 0 0 1 0 0 0')
    if k.get('qvel') is not None: k.set('qvel',k.get('qvel')+' 0 0 0 0 0 0')
xml=out/'marker_diagnostic.xml'; b.write(xml,encoding='utf-8'); m=mj.MjModel.from_xml_path(str(xml)); d=mj.MjData(m)
assert m.nq==m0.nq+7 and m.nv==m0.nv+6 and m.nu==m0.nu and m.na==m.nmocap==0
J=mj.mjtObj.mjOBJ_JOINT; C=mj.mjtObj.mjOBJ_CAMERA
for i in range(m0.njnt):
    n=mj.mj_id2name(m0,J,i); j=mj.mj_name2id(m,J,n); assert j>=0 and m.jnt_qposadr[j]==m0.jnt_qposadr[i] and m.jnt_dofadr[j]==m0.jnt_dofadr[i]
marker=mj.mj_name2id(m,J,'s2s_sync_marker_free'); assert m.jnt_qposadr[marker]==m0.nq and m.jnt_dofadr[marker]==m0.nv
cam0=mj.mj_name2id(m0,C,'left_Camera'); cam=mj.mj_name2id(m,C,'left_Camera'); f=360/math.tan(math.radians(float(m0.cam_fovy[cam0]))/2); K=np.array([[f,0,640],[0,f,360],[0,0,1.]])
rows=json.loads((root/'live'/'moving.json').read_text())['frames'][:100]; assert len(rows)==100 and abs(m0.opt.timestep-1/60)<1e-10
rng=np.random.default_rng(20261206); grid=np.array([(u,v) for v in (220,340,460,580) for u in (140,340,540,740,940,1140)],float); recent=[]; depth=.12

def find_marker(a):
    p=a.astype(np.int16); mask=(p[:,:,0]-p[:,:,1]>35)&(p[:,:,2]-p[:,:,1]>35)
    labels,n=label(mask); count=np.bincount(labels.ravel()); count[0]=0
    if n==0 or count.max()<20: return None,int(mask.sum())
    i=int(count.argmax()); yy,xx=np.where(labels==i); return [float(np.median(xx)),float(np.median(yy))],int(count[i])
res=[]; saved=[]
with Worker('ipc',out,xml,os.environ['RENDER']) as w:
    epoch=time.perf_counter()
    for i,s in enumerate(rows):
        d0.qpos[:]=s['qpos']; d0.qvel[:]=s['qvel']; d0.ctrl[:]=s['ctrl']; d0.time=s['time']; mj.mj_forward(m0,d0)
        assert np.max(np.abs(d0.cam_xpos[cam0]-s['camera_pos']))<1e-10 and np.max(np.abs(d0.cam_xmat[cam0]-s['camera_rot']))<1e-10
        options=[j for j,g in enumerate(grid) if j not in recent[-12:] and (not recent or np.linalg.norm(g-grid[recent[-1]])>=120)]; code=int(rng.choice(options)); recent.append(code); u,v=grid[code]; local=np.array([(u-K[0,2])*depth/K[0,0],-(v-K[1,2])*depth/K[1,1],-depth]); point=d0.cam_xpos[cam0]+d0.cam_xmat[cam0].reshape(3,3)@local
        q=np.r_[s['qpos'],point,1,0,0,0]; vel=np.r_[s['qvel'],np.zeros(6)]; d.qpos[:]=q; d.qvel[:]=vel; d.ctrl[:]=s['ctrl']; d.time=s['time']; mj.mj_forward(m,d)
        assert np.max(np.abs(d.cam_xpos[cam]-d0.cam_xpos[cam0]))<1e-10 and np.max(np.abs(d.cam_xmat[cam]-d0.cam_xmat[cam0]))<1e-10
        target=epoch+i*.1; time.sleep(max(0,target-time.perf_counter())); a,ms,gpu=w.frame(dict(time=s['time'],qpos=q.tolist(),qvel=vel.tolist(),ctrl=s['ctrl'])); done=time.perf_counter()
        obs,n=find_marker(a); er=float(np.linalg.norm(np.asarray(obs)-grid[code])) if obs is not None else None
        rr=dict(frame=i,sim_time=s['time'],actual_live_frame=s['frame'],code=code,expected_px=grid[code].tolist(),observed_px=obs,error_px=er,marker_pixels=n,marker_world=point.tolist(),completion_ms=(done-target)*1000,render_ipc_ms=ms,rgb_sha256=hashlib.sha256(a.tobytes()).hexdigest()); res.append(rr); saved.append(a.copy());
        if i%10==0: (out/'frames.json').write_text(json.dumps(res,indent=2)); print('marked frame',i,er,flush=True)
for i,a in enumerate(saved): Image.fromarray(a).save(out/f'{i:03}.png')
(out/'frames.json').write_text(json.dumps(res,indent=2)); errs=[r['error_px'] for r in res if r['error_px'] is not None]; result=dict(frames=len(res),visible=len(errs),within_5px=sum(e<=5 for e in errs),rmse_px=float(np.sqrt(np.mean(np.square(errs)))) if errs else None,max_error_px=max(errs) if errs else None,actual_live_source='live/moving.json',model_sha256=hashlib.sha256(model.read_bytes()).hexdigest(),diagnostic_model_sha256=hashlib.sha256(xml.read_bytes()).hexdigest(),physics_steps_in_marker_replay=0,scope='Diagnostic copy replays actual final-Tint 60Hz/10Hz live states with independent visual frame code; not direct GPU exposure timestamps.')
result['pass']=bool(result['frames']==100 and result['visible']==100 and result['within_5px']==100 and result['rmse_px']<=3)
(out/'summary.json').write_text(json.dumps(result,indent=2)); print(result,flush=True); raise SystemExit(0 if result['pass'] else 2)
