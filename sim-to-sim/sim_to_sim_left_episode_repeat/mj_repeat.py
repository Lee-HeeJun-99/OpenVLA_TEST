import os,json,time,hashlib
from pathlib import Path
import numpy as np
import mujoco as mj
from worker import Worker
out=Path(os.environ['OUT']); model=out/'reference/tint.xml'; binary=os.environ['RENDER']; N=int(os.environ.get('S2S_EPISODES','10'))
m=mj.MjModel.from_xml_path(str(model)); d=mj.MjData(m)
assert abs(m.opt.timestep-1/60)<1e-10 and m.na==m.nmocap==0
seq=json.loads((out/'reference/moving.json').read_text())['frames']; assert len(seq)==600
assert all(len(s['qpos'])==m.nq and len(s['qvel'])==m.nv and len(s['ctrl'])==m.nu for s in seq)
def state(): return dict(time=float(d.time),qpos=d.qpos.tolist(),qvel=d.qvel.tolist(),ctrl=d.ctrl.tolist())
def sha(a): return hashlib.sha256(a.tobytes()).hexdigest()
checks=[]; probes=[]; summary=[]
with Worker('live_worker',out,model,binary) as w:
 for i in [0,100,200,300,400,599]:
  a,_,_=w.frame(seq[i]); (w.ipc/f'{w.k-1}.seconds').unlink(); checks.append(dict(frame=i,exact=sha(a)==seq[i]['rgb_sha256']))
 (out/'mj_preflight.json').write_text(json.dumps(checks,indent=2)); assert all(r['exact'] for r in checks)
 for ep in range(N):
  mj.mj_resetData(m,d); d.qpos[:]=seq[0]['qpos'];d.qvel[:]=seq[0]['qvel'];d.ctrl[:]=seq[0]['ctrl'];mj.mj_forward(m,d)
  reset=state(); err=max(float(np.max(np.abs(np.asarray(reset[k])-np.asarray(seq[0][k])))) for k in ('qpos','qvel','ctrl')); assert err<=1e-9 and d.time==0
  epoch=time.perf_counter(); prev=None; rows=[]
  with (out/f'mj_episode_{ep+1:02d}.jsonl').open('w',buffering=1) as f:
   for i in range(500):
    target=epoch+i*.1;time.sleep(max(0,target-time.perf_counter())); start=time.perf_counter()
    d.ctrl[:]=seq[i]['ctrl']
    for j in range(6): mj.mj_step(m,d)
    phys=time.perf_counter(); s=state(); assert np.isfinite(d.qpos).all() and np.isfinite(d.qvel).all()
    a,ipc,internal=w.frame(s); (w.ipc/f'{w.k-1}.seconds').unlink(); ready=time.perf_counter(); h=sha(a)
    r=dict(frame=i,tick=(i+1)*6,sim_elapsed=float(d.time),completion_ms=(ready-target)*1000,physics_ms=(phys-start)*1000,ipc_ms=ipc,internal_ms=internal,sha256=h,adjacent_duplicate=h==prev,warnings=[int(x.number) for x in d.warning]);prev=h
    f.write(json.dumps(r,allow_nan=False)+'\n');rows.append(r)
    if i in (0,100,200,300,400,499): probes.append(dict(episode=ep+1,frame=i,state=s,sha256=h))
  time.sleep(max(0,epoch+50-time.perf_counter()))
  e=max(abs(r['sim_elapsed']-(i+1)*.1) for i,r in enumerate(rows)); summary.append(dict(episode=ep+1,frames=len(rows),reset_error=err,reset_pass=True,max_sim_error_s=e,deadline_misses=sum(r['completion_ms']>100 for r in rows),duplicates=sum(r['adjacent_duplicate'] for r in rows),warnings=max(max(r['warnings'],default=0) for r in rows),wall_elapsed_s=time.perf_counter()-epoch,pass_timing=bool(len(rows)==500 and e<=.001 and all(r['tick']==(i+1)*6 for i,r in enumerate(rows)))))
  (out/'mj_repeat_partial.json').write_text(json.dumps(summary,indent=2)); print('MuJoCo episode',ep+1,summary[-1],flush=True)
results=[]
with Worker('verify_worker',out,model,binary) as w:
 for p in probes:
  a,_,_=w.frame(p['state']);(w.ipc/f'{w.k-1}.seconds').unlink();results.append(dict(episode=p['episode'],frame=p['frame'],exact=sha(a)==p['sha256']))
(out/'mj_freshness.json').write_text(json.dumps(results,indent=2)); good=len(summary)==N and all(r['pass_timing'] and r['reset_pass'] and r['warnings']==0 for r in summary) and len(results)==6*N and all(r['exact'] for r in results)
(out/'mj_repeat_summary.json').write_text(json.dumps(dict(episodes=summary,preflight=checks,independent_replay=results,diagnostic_pass=good,exact_exposure_timestamp_verified=False),indent=2));raise SystemExit(0 if good else 2)
