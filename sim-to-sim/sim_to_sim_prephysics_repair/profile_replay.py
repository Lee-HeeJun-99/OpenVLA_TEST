"""Reproduce the exact historical state sequence, isolate fixed state vs changing state.
The scheduling test does not skip, replace or conceal late frames. No physics tuning.
"""
import os,json,time,hashlib,traceback
from pathlib import Path
import numpy as np
import mujoco as mj
from worker import Worker,wait
root=Path(os.environ['OUT']); out=root/'profile'; out.mkdir(exist_ok=True)
ref=Path(os.environ['REF']); model=root/'tint.xml'; binary=os.environ['RENDER']
assert hashlib.sha256(model.read_bytes()).hexdigest()=='2aa6f4798cb28e46c8da37a8ac8385d737134ae582bcbb43a8918117a7ec426b'
m=mj.MjModel.from_xml_path(str(model)); assert abs(m.opt.timestep-1/60)<1e-10 and m.na==m.nmocap==0
hold=json.loads((ref/'live/hold.json').read_text())['frames']; moving=json.loads((ref/'live/moving.json').read_text())['frames']; assert len(hold)==len(moving)==600
assert all(len(r['qpos'])==m.nq and len(r['qvel'])==m.nv and len(r['ctrl'])==m.nu for r in hold+moving)
# Fixed state chosen from the measured historical stall interval, not a fitted value.
cases=[('hold_A',hold),('fixed_112',[hold[112]]*600),('moving_A',moving),('hold_B',hold)]
summary={}; bad=False
for tag,seq in cases:
 rows=[]; error=None
 try:
  with Worker(tag,out,model,binary) as w:
   for _ in range(5):
    a,_,_=w.frame(seq[0]); (w.ipc/f'{w.k-1}.profile').unlink(); (w.ipc/f'{w.k-1}.seconds').unlink()
   epoch=time.perf_counter(); wall=time.time()
   for i,s in enumerate(seq):
    target=epoch+i*.1; time.sleep(max(0,target-time.perf_counter())); start=time.perf_counter()
    a,ipc,internal=w.frame(s); done=time.perf_counter(); p=w.ipc/f'{w.k-1}.profile'; wait(p,w.p,15); timings=list(map(float,p.read_text().split())); assert len(timings)==4 and np.isfinite(timings).all(); p.unlink(); (w.ipc/f'{w.k-1}.seconds').unlink()
    sha=hashlib.sha256(a.tobytes()).hexdigest(); r=dict(frame=i,source_frame=s['frame'],wall_start_unix=wall+start-epoch,worker_pid=w.p.pid,dispatch_late_ms=(start-target)*1000,completion_ms=(done-target)*1000,service_ms=(done-start)*1000,ipc_ms=ipc,internal_ms=internal,update_ms=timings[0],submit_ms=timings[1],wait_ms=timings[2],text_ms=timings[3],rgb_sha256=sha,expected_historical_sha256=s['rgb_sha256'],historical_rgb_exact=sha==s['rgb_sha256'])
    rows.append(r)
    with (out/f'{tag}.jsonl').open('a') as f: f.write(json.dumps(r,allow_nan=False)+'\n')
    if i%100==0: print(tag,i,'service',r['service_ms'],'lag',r['completion_ms'],flush=True)
 except Exception as e: error=repr(e); (out/f'{tag}.error').write_text(traceback.format_exc())
 stages=('update_ms','submit_ms','wait_ms','text_ms'); slow=[r for r in rows if r['internal_ms']>100]
 s=dict(frames=len(rows),error=error,deadline_misses=sum(r['completion_ms']>100 for r in rows),service_over_100=sum(r['service_ms']>100 for r in rows),internal_over_100=len(slow),late_only=sum(r['completion_ms']>100 and r['service_ms']<=100 for r in rows),historical_rgb_exact=sum(r['historical_rgb_exact'] for r in rows),maximum_completion_ms=max((r['completion_ms'] for r in rows),default=None),p95_service_ms=float(np.percentile([r['service_ms'] for r in rows],95)) if rows else None,slow_stage_dominance={k:sum(max(stages,key=lambda a:r[a])==k for r in slow) for k in stages},slow_frames=[r['frame'] for r in slow],physics_steps=0)
 s['pass']=bool(len(rows)==600 and error is None and s['deadline_misses']==0 and s['historical_rgb_exact']==600)
 summary[tag]=s; (out/'summary.json').write_text(json.dumps(summary,indent=2,allow_nan=False)); print(tag,s,flush=True); bad|=not s['pass']
raise SystemExit(2 if bad else 0)
