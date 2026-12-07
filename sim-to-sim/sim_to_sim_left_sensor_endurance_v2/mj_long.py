import os,json,time,hashlib
from pathlib import Path
import numpy as np
import mujoco as mj
from worker import Worker
out=Path(os.environ['OUT']); ref=out/'reference'; model=ref/'tint.xml'; binary=os.environ['RENDER']
m=mj.MjModel.from_xml_path(str(model)); d=mj.MjData(m)
assert abs(m.opt.timestep-1/60)<1e-10 and m.na==m.nmocap==0
seq=json.loads((ref/'moving.json').read_text())['frames']; assert len(seq)==600
assert all(len(s['qpos'])==m.nq and len(s['qvel'])==m.nv and len(s['ctrl'])==m.nu for s in seq)
def state(): return dict(time=float(d.time),qpos=d.qpos.tolist(),qvel=d.qvel.tolist(),ctrl=d.ctrl.tolist())
def sha(a): return hashlib.sha256(a.tobytes()).hexdigest()
# Verify worker with known images; no live physics in this preflight.
checks=[]; probes=[]
with Worker('live_worker',out,model,binary) as w:
 for i in [0,100,200,300,400,599]:
  a,_,_=w.frame(seq[i]); (w.ipc/f'{w.k-1}.seconds').unlink(); checks.append(dict(frame=i,exact=sha(a)==seq[i]['rgb_sha256']))
 (out/'mj_preflight.json').write_text(json.dumps(checks,indent=2))
 # Existing archived start state and existing control sequence; no gains/physics settings changed.
 d.qpos[:]=seq[0]['qpos'];d.qvel[:]=seq[0]['qvel'];d.ctrl[:]=seq[0]['ctrl'];mj.mj_forward(m,d)
 epoch=time.perf_counter(); prev=None; count=0
 with (out/'mj_frames.jsonl').open('w',buffering=1) as f:
  for i in range(18000):
   if time.perf_counter() >= epoch+1800: break
   target=epoch+i*.1;time.sleep(max(0,target-time.perf_counter())); start=time.perf_counter()
   d.ctrl[:]=seq[i%600]['ctrl']
   for j in range(6): mj.mj_step(m,d)
   phys=time.perf_counter(); s=state(); assert np.isfinite(d.qpos).all() and np.isfinite(d.qvel).all()
   a,ipc,internal=w.frame(s); (w.ipc/f'{w.k-1}.seconds').unlink(); ready=time.perf_counter(); h=sha(a)
   r=dict(wall_elapsed_s=ready-epoch,wall_unix_s=time.time(),frame=i,tick=(i+1)*6,sim_elapsed=float(d.time),completion_ms=(ready-target)*1000,dispatch_late_ms=(start-target)*1000,physics_ms=(phys-start)*1000,ipc_ms=ipc,internal_ms=internal,**w.last_profile,sha256=h,adjacent_duplicate=h==prev,warnings=[int(x.number) for x in d.warning],ncon=int(d.ncon));prev=h
   f.write(json.dumps(r,allow_nan=False)+'\n');count+=1
   if r['ipc_ms']>100 or r['internal_ms']>100:
    with (out/'mj_slow_events.jsonl').open('a') as slow: slow.write(json.dumps(r,allow_nan=False)+'\n')
   if i%600==0 or i==17999:
    probes.append(dict(frame=i,state=s,sha256=h));(out/'mj_probe_states.json').write_text(json.dumps(probes,allow_nan=False));print('MuJoCo frame',i,r['completion_ms'],flush=True)
 time.sleep(max(0,epoch+1800-time.perf_counter()))
 (out/'mj_end.json').write_text(json.dumps(dict(frames=count,physics_ticks=count*6,wall_elapsed_s=time.perf_counter()-epoch)))
# Independent worker on saved live states (not timed); image identity is sampled, not a per-frame exposure proof.
results=[]
with Worker('verify_worker',out,model,binary) as w:
 for p in probes:
  a,_,_=w.frame(p['state']);(w.ipc/f'{w.k-1}.seconds').unlink();results.append(dict(frame=p['frame'],exact=sha(a)==p['sha256']))
(out/'mj_freshness.json').write_text(json.dumps(results,indent=2))
