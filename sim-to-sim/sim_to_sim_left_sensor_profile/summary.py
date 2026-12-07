import os,json
from pathlib import Path
import numpy as np
p=Path(os.environ['OUT']); N=1800
s={}
def read(n,default):
 try:return json.loads((p/n).read_text())
 except FileNotFoundError:return default
for engine in ('isaac','mj'):
 path=p/f'{engine}_frames.jsonl'; rows=[json.loads(x) for x in path.read_text().splitlines()] if path.exists() else []
 if not rows:s[engine]={'frames':0,'pass':False};continue
 ticks=np.array([r['tick'] for r in rows]); t=np.array([r['sim_elapsed'] for r in rows]); elapsed=np.array([r['completion_ms'] for r in rows]); end=read(f'{engine}_end.json',{})
 a=dict(frames=len(rows),missing=max(0,N-len(rows)),frame_ids_contiguous=[r['frame'] for r in rows]==list(range(len(rows))),tick_spacing_6=bool(np.all(np.diff(ticks)==6)),max_sim_schedule_error_s=float(np.max(np.abs(t-(np.arange(len(t))+(engine=='mj'))*.1))),deadline_misses=int(np.sum(elapsed>100)),p95_completion_ms=float(np.percentile(elapsed,95)),p99_completion_ms=float(np.percentile(elapsed,99)),max_completion_ms=float(max(elapsed)),adjacent_duplicate_rgb=sum(r['adjacent_duplicate'] for r in rows),wall_elapsed_s=end.get('wall_elapsed_s'))
 a['timing_pass']=bool(len(rows)==N and a['frame_ids_contiguous'] and a['tick_spacing_6'] and a['max_sim_schedule_error_s']<=.001 and a['deadline_misses']==0 and a['wall_elapsed_s'] is not None and 179.9<=a['wall_elapsed_s']<=180.1)
 if engine=='isaac':
  err=[r['marker_error_px'] for r in rows if r['marker_error_px'] is not None]; a.update(fresh_metadata=sum(r['fresh_metadata'] for r in rows),marker_visible=len(err),marker_within_5px=sum(r['marker_error_px'] is not None and r['marker_error_px']<=5 and r['marker_in_view'] and r['marker_candidates']==1 for r in rows),marker_rmse_px=float(np.sqrt(np.mean(np.square(err)))) if err else None)
  a['freshness_pass']=bool(a['fresh_metadata']==N and a['marker_within_5px']==N and a['marker_rmse_px'] is not None and a['marker_rmse_px']<=3 and a['adjacent_duplicate_rgb']==0)
 else:
  pre=read('mj_preflight.json',[]); fresh=read('mj_freshness.json',[]);a.update(preflight_exact=sum(r['exact'] for r in pre),sampled_freshness_exact=sum(r['exact'] for r in fresh),sampled_freshness_count=len(fresh),physics_warning_max=max(max(r['warnings'],default=0) for r in rows));a['freshness_pass']=bool(len(pre)==6 and all(r['exact'] for r in pre) and len(fresh)==31 and all(r['exact'] for r in fresh));a['freshness_scope']='sampled independent same-state rendering, not per-frame exposure proof; identical images may be legitimate'
 a['pass']=a['timing_pass'] and a['freshness_pass'];s[engine]=a
s['phase_exit_codes']=read('phase_exit_codes.json',{});s['diagnostic_gate']=all(s[e].get('pass',False) for e in ('isaac','mj')) and all(s['phase_exit_codes'].get(e)==0 for e in ('isaac','mj'));s['exact_exposure_timestamp_verified']=False;s['dynamics_controller_vla_approved']=False;s['environment_final_approved']=False

def stats(rows,keys):
 return {k:dict(p50=float(np.percentile([r[k] for r in rows],50)),p95=float(np.percentile([r[k] for r in rows],95)),p99=float(np.percentile([r[k] for r in rows],99)),maximum=float(max(r[k] for r in rows))) for k in keys if rows and all(k in r for r in rows)}
isa=read('isaac_tick_profile.json',[]); s['isaac_tick_profile']=stats(isa,['action_ms','marker_ms','update_ms','frame_get_ms'])
for name,keys in [('isaac',['diagnostic_ms']),('mj',['physics_ms','ipc_ms','internal_ms','send_ms','wait_rgb_ms','read_rgb_ms','wait_seconds_ms'])]:
 path=p/f'{name}_frames.jsonl'; rr=[json.loads(x) for x in path.read_text().splitlines()] if path.exists() else []; s[name+'_profile']=stats(rr,keys)
 if name=='isaac':
  s['marker_by_code']={str(c):dict(count=sum(r['marker_code']==c for r in rr),missing=sum(r['marker_code']==c and r['marker_error_px'] is None for r in rr),out_of_view=sum(r['marker_code']==c and not r['marker_in_view'] for r in rr)) for c in range(24)}
 if name=='mj': s['mj_slow_frames']=[r for r in rr if r['ipc_ms']>100]
(p/'profile_summary.json').write_text(json.dumps(s,indent=2,allow_nan=False));print(json.dumps(s,indent=2));raise SystemExit(0 if s['diagnostic_gate'] else 2)
