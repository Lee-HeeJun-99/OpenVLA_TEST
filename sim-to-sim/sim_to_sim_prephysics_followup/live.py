import os, json, time, subprocess, hashlib, re, math
from pathlib import Path
import numpy as np
import mujoco as mj
from PIL import Image
out=Path(os.environ['OUT']); xml=os.environ['MODEL']; binary=os.environ['RENDER']
assert mj.__version__=='3.15.0', mj.__version__
m=mj.MjModel.from_xml_path(xml)
assert m.na==m.nmocap==0 and abs(m.opt.timestep-1/60)<1e-10
home=mj.mj_name2id(m,mj.mjtObj.mjOBJ_KEY,'home'); cam=mj.mj_name2id(m,mj.mjtObj.mjOBJ_CAMERA,'left_Camera'); aid=mj.mj_name2id(m,mj.mjtObj.mjOBJ_ACTUATOR,'joint_1_position'); assert min(home,cam,aid)>=0
steps=6; N=int(os.environ.get("S2S_LIVE_FRAMES","600")); assert N>=100; period=.1
(out/'config.json').write_text(json.dumps(dict(version=mj.__version__,timestep=m.opt.timestep,steps_per_frame=steps,frames=N,period=period,model=xml,renderer=binary,initial_key='home',control='home targets; joint_1_position + 2 degree sine, period 4s in moving case',scheduler='six physics steps in a batch at each wall-clock sensor slot; not hard real-time individual physics ticks',marker=False),indent=2))
def wait(p,proc,timeout=60):
 end=time.monotonic()+timeout
 while not p.exists():
  if proc.poll() is not None: raise RuntimeError(f'worker exit {proc.returncode}: {p}')
  if time.monotonic()>end: raise TimeoutError(str(p))
  time.sleep(.001)
class Worker:
 def __init__(self,tag):
  self.ipc=out/tag; self.ipc.mkdir(); self.log=out/(tag+'.log'); self.f=self.log.open('w'); self.p=None; self.k=0
 def __enter__(self):
  try:
   self.p=subprocess.Popen([binary,xml,str(self.ipc/'unused.png'),'--backend=filament','--camera=left_Camera','--width=1280','--height=720','--steps=0','--geomgroup=111000'],stdin=subprocess.PIPE,stdout=self.f,stderr=subprocess.STDOUT,text=True,env=dict(os.environ,S2S_PERSIST_DIR=str(self.ipc),S2S_DITHER_OFF='1',S2S_UV_FALLBACK='1'))
   wait(self.ipc/'ready',self.p,180); return self
  except BaseException:
   self.__exit__(*__import__('sys').exc_info()); raise
 def frame(self,r):
  k=self.k; self.k+=1; t=time.perf_counter(); self.p.stdin.write(' '.join([str(k)]+[format(float(v),'.17g') for v in [r['time'],*r['qpos'],*r['qvel'],*r['ctrl']]])+'\n'); self.p.stdin.flush(); p=self.ipc/f'{k}.rgb'; wait(p,self.p,15); a=np.fromfile(p,np.uint8).reshape(720,1280,3); p.unlink(); s=self.ipc/f'{k}.seconds'; wait(s,self.p); gpu=float(s.read_text())*1000; profile=self.ipc/f"{k}.profile"; wait(profile,self.p); self.timings=list(map(float,profile.read_text().split())); assert len(self.timings)==4 and np.isfinite(self.timings).all(); profile.unlink(); s.unlink(); return a,(time.perf_counter()-t)*1000,gpu
 def __exit__(self,typ,val,tb):
  try:
   if self.p is not None and self.p.poll() is None:
    if typ is None:
     self.p.stdin.write('-1\n'); self.p.stdin.flush(); assert self.p.wait(timeout=60)==0
    else: self.p.kill(); self.p.wait()
  finally:
   if self.p is not None and self.p.poll() is None: self.p.kill(); self.p.wait()
   self.f.close()
def snapshot(d):
 return dict(time=float(d.time),qpos=d.qpos.tolist(),qvel=d.qvel.tolist(),ctrl=d.ctrl.tolist(),camera_pos=d.cam_xpos[cam].tolist(),camera_rot=d.cam_xmat[cam].tolist(),ncon=int(d.ncon),warnings=[int(d.warning[i].number) for i in range(int(mj.mjtWarning.mjNWARNING))])
def initial():
 d=mj.MjData(m); mj.mj_resetDataKeyframe(m,d,home); mj.mj_forward(m,d); return d
base=initial().ctrl.copy()
def advance(d,moving):
 for _ in range(steps):
  d.ctrl[:]=base
  if moving: d.ctrl[aid]=np.clip(base[aid]+math.radians(2)*math.sin(2*math.pi*d.time/4),*m.actuator_ctrlrange[aid])
  mj.mj_step(m,d)
 # Update camera transforms at the post-step state, as the renderer also does.
 mj.mj_forward(m,d)
 assert np.isfinite(d.qpos).all() and np.isfinite(d.qvel).all() and np.isfinite(d.qacc).all()
 return snapshot(d)
def digest(a): return hashlib.sha256(a.tobytes()).hexdigest()
results={}
for tag,moving in [('hold',False),('moving',True),('hold_repeat',False)]:
 # Independent, unpaced physics-only control; same state updates, no RGB.
 ref=initial(); expected=[advance(ref,moving) for _ in range(N)]
 prior_tag='moving' if moving else 'hold'; prior=json.loads((Path(os.environ['REF'])/'live'/f'{prior_tag}.json').read_text())['frames']; assert len(prior)==N
 d=initial(); records=[]; saved={}; selected=tuple(sorted(set([0,N//4,N//2,N-1])))
 with Worker(tag) as w:
  for _ in range(5): w.frame(snapshot(d))
  epoch=time.perf_counter()
  for i in range(N):
   target=epoch+i*period; time.sleep(max(0,target-time.perf_counter())); start=time.perf_counter()
   r=advance(d,moving); after=time.perf_counter(); a,render,gpu=w.frame(r); done=time.perf_counter()
   r.update(frame=i,target_wall_s=target-epoch,actual_dispatch_wall_s=start-epoch,actual_completion_wall_s=done-epoch,target_sim_time=(i+1)*period,physics_ms=(after-start)*1000,render_ipc_ms=render,render_internal_ms=gpu,dispatch_late_ms=(start-target)*1000,completion_ms=(done-target)*1000,rgb_sha256=digest(a),state_max_error=max(float(np.max(np.abs(np.asarray(r[key])-expected[i][key]))) for key in ['qpos','qvel','ctrl','camera_pos','camera_rot']))
   records.append(r)
   r.update(dict(zip(("update_ms","submit_ms","wait_ms","text_ms"),w.timings))); r['historical_rgb_exact']=r['rgb_sha256']==prior[i]['rgb_sha256']; r['historical_state_max_error']=max(float(np.max(np.abs(np.asarray(r[key])-prior[i][key]))) for key in ['qpos','qvel','ctrl','camera_pos','camera_rot']); r['wall_epoch_s']=time.time(); r['service_ms']=(done-start)*1000
   with (out/f'{tag}.jsonl').open('a') as jf: jf.write(json.dumps(r,allow_nan=False)+'\n')
   if i in selected: saved[i]=a.copy()
 for i,a in saved.items(): Image.fromarray(a).save(out/f'{tag}_{i:03}.png')
 fresh={}
 for i in selected:
  with Worker(f'{tag}_fresh_{i}') as w: a,_,_=w.frame(records[i])
  fresh[str(i)]=dict(exact=bool(np.array_equal(a,saved[i])),mae=float(np.abs(a.astype(np.int16)-saved[i].astype(np.int16)).mean()/255))
 log=(out/(tag+'.log')).read_text(errors='replace'); effective=re.findall(r'S2S_DITHER_EFFECTIVE=(\d+) TAA=(\d+)',log); uv=set(re.findall(r'S2S_UV_FALLBACK=([^\s]+)',log))
 metrics=dict(frames=len(records),physics_steps=N*steps,sim_time=records[-1]['time'],max_sim_time_error=max(abs(r['time']-r['target_sim_time']) for r in records),max_state_error=max(r['state_max_error'] for r in records),max_physics_warning=max(max(r['warnings'],default=0) for r in records),deadline_misses=sum(r['completion_ms']>100 for r in records),max_completion_ms=max(r['completion_ms'] for r in records),mean_physics_ms=float(np.mean([r['physics_ms'] for r in records])),p95_completion_ms=float(np.percentile([r['completion_ms'] for r in records],95)),mean_render_ipc_ms=float(np.mean([r['render_ipc_ms'] for r in records])),unique_rgb=len({r['rgb_sha256'] for r in records}),attribute_warnings=log.count('missing required attributes'),dither_taa=effective,uv_count=len(uv),fresh=fresh,camera_translation_range_m=float(np.max(np.linalg.norm(np.array([r['camera_pos'] for r in records])-records[0]['camera_pos'],axis=1))))
 js=[mj.mj_name2id(m,mj.mjtObj.mjOBJ_JOINT,n) for n in [f'joint_{i}' for i in range(1,7)]+['gripper_joint_1','gripper_joint_2']]; q=np.asarray([r['qpos'] for r in records])[:,m.jnt_qposadr[js]]; q0=np.asarray(initial().qpos)[m.jnt_qposadr[js]]; metrics['arm_max_deviation_deg']=float(np.max(np.abs(q[:,:6]-q0[:6]))*180/np.pi); metrics['finger_max_deviation_mm']=float(np.max(np.abs(q[:,6:]-q0[6:]))*1000); metrics['hold_stability_pass']=bool(metrics['arm_max_deviation_deg']<=.1 and metrics['finger_max_deviation_mm']<=.5 and metrics['camera_translation_range_m']<=.002) if not moving else None; metrics['hold_stability_not_part_of_timing_pass']=True
 metrics['historical_rgb_exact']=sum(r['historical_rgb_exact'] for r in records); metrics['historical_state_max_error']=max(r['historical_state_max_error'] for r in records); metrics['stage_ms']={k:dict(mean=float(np.mean([r[k] for r in records])),maximum=max(r[k] for r in records),p95=float(np.percentile([r[k] for r in records],95))) for k in ('update_ms','submit_ms','wait_ms','text_ms','physics_ms','render_ipc_ms')}; metrics['service_over_100']=sum(r['service_ms']>100 for r in records); metrics['internal_over_100']=sum(r['render_internal_ms']>100 for r in records); metrics['slow_frames']=[dict(frame=r['frame'],completion_ms=r['completion_ms'],service_ms=r['service_ms'],dominant_stage=max(('update_ms','submit_ms','wait_ms','text_ms','physics_ms'),key=lambda k:r[k])) for r in records if r['service_ms']>100]
 metrics['pass']=bool(metrics['frames']==N and metrics['max_sim_time_error']<1e-8 and metrics['max_state_error']<1e-10 and metrics['max_physics_warning']==0 and metrics['deadline_misses']==0 and metrics['attribute_warnings']==0 and effective and all(x==('0','0') for x in effective) and len(uv)==36 and all(x['exact'] for x in fresh.values()))
 (out/f'{tag}.json').write_text(json.dumps(dict(summary=metrics,frames=records),indent=2)); results[tag]=metrics; print(tag,metrics,flush=True)
(out/'summary.json').write_text(json.dumps(results,indent=2)); raise SystemExit(0 if all(v['pass'] for v in results.values()) else 2)
