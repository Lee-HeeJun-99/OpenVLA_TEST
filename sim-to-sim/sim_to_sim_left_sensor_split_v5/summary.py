import json,os
from pathlib import Path
import numpy as np
p=Path(os.environ['OUT']); N=1800
def read(name,default):
 f=p/name;return json.loads(f.read_text()) if f.exists() else default
f=p/'isaac_frames.jsonl'; rows=[json.loads(l) for l in f.read_text().splitlines()] if f.exists() else []
end=read('isaac_end.json',{}); phase=read('phase_exit_codes.json',{}); prof=read('isaac_tick_profile.json',[])
s=dict(frames=len(rows),target=N,phase_exit_codes=phase,end=end,environment_final_approved=False,dynamics_controller_vla_approved=False,exact_exposure_timestamp_verified=False)
if rows:
 ticks=np.array([r['tick'] for r in rows]); sim=np.array([r['sim_elapsed'] for r in rows]); expected=np.arange(len(rows))*.1
 errs=[r['marker_error_px'] for r in rows if r['marker_error_px'] is not None]
 render=[r['render_elapsed'] for r in rows]; render_error=float(np.max(np.abs(np.array(render)-expected))) if all(x is not None for x in render) else None
 s.update(frame_ids_contiguous=[r['frame'] for r in rows]==list(range(len(rows))),tick_spacing_6=bool(np.all(np.diff(ticks)==6)),max_sim_schedule_error_s=float(np.max(np.abs(sim-expected))),max_render_schedule_error_s=render_error,deadline_misses=sum(r['completion_ms']>100 for r in rows),fresh_metadata=sum(r['fresh_metadata'] for r in rows),adjacent_duplicates=sum(r['adjacent_duplicate'] for r in rows),marker_detected=len(errs),marker_within_5px=sum(r['marker_error_px'] is not None and r['marker_error_px']<=5 and r['marker_in_view'] and r['marker_candidates']==1 for r in rows),marker_rmse_px=float(np.sqrt(np.mean(np.square(errs)))) if errs else None)
 s['marker_by_code']={str(c):dict(count=sum(r['marker_code']==c for r in rows),missing=sum(r['marker_code']==c and r['marker_error_px'] is None for r in rows),outside_5px=sum(r['marker_code']==c and r['marker_error_px'] is not None and r['marker_error_px']>5 for r in rows)) for c in range(24)}
 s['timing_pass']=bool(len(rows)==N and s['frame_ids_contiguous'] and s['tick_spacing_6'] and s['max_sim_schedule_error_s']<=.001 and s['deadline_misses']==0 and end.get('wall_elapsed_s') is not None and 179.9<=end['wall_elapsed_s']<=180.1)
 s['timeline_max_absolute_error_s']=max(r['timeline_absolute_error_s'] for r in rows)
 s['timeline_max_relative_error_s']=float(np.max(np.abs(np.array([r['raw_timeline_elapsed'] for r in rows])-expected)))
 s['timeline_pass']=bool(s['timeline_max_absolute_error_s']<=.001 and s['timeline_max_relative_error_s']<=.001)
 s['rgb_content_pass']=bool(s['fresh_metadata']==N and s['adjacent_duplicates']==0 and s['marker_within_5px']==N and s['marker_rmse_px'] is not None and s['marker_rmse_px']<=3)
 s['freshness_pass']=bool(s['fresh_metadata']==N and s['adjacent_duplicates']==0 and s['marker_within_5px']==N and s['marker_rmse_px'] is not None and s['marker_rmse_px']<=3 and render_error is not None and render_error<=.001)
else:s.update(timing_pass=False,freshness_pass=False)
def stats(values):return {k:float(v) for k,v in zip(['p50','p95','p99','maximum'],[*np.percentile(values,[50,95,99]),max(values)])} if values else None
s['profile_ms']={k:stats([r[k] for r in prof if k in r and (k not in ('update_ms','marker_ms','frame_get_ms') or r['rendered'])]) for k in ('action_ms','physics_ms','marker_ms','update_ms','frame_get_ms','app_update_ms','timeline_set_ms')}
updates=read('update_records.json',[])
s['update_records_count']=len(updates)
s['two_updates_per_sample']=bool(rows and len(updates)==len(rows) and all(u['frame']==r['frame'] and u['sha256']==r['sha256'] and 'first_update_ms' in u and 'second_update_ms' in u for u,r in zip(updates,rows)) and end.get('render_calls')==2*(len(rows)+6))
s['first_update_ms']=stats([u['first_update_ms'] for u in updates])
s['second_update_ms']=stats([u['second_update_ms'] for u in updates])
s['frame_interval_ms']=stats([100*(b['frame']-a['frame'])+b['completion_ms']-a['completion_ms'] for a,b in zip(rows,rows[1:])])
s['dispatch_late_ms']=stats([r['dispatch_late_ms'] for r in rows])
s['diagnostic_ms']=stats([r['diagnostic_ms'] for r in rows])
log=p/'isaac.log'
s['fatal_exception']=not log.is_file() or 'A0509_CONTROL_FATAL_EXCEPTION' in log.read_text(errors='replace')
s['callback_count_matches']=bool(end and end.get('physics_ticks')==end.get('manual_physics_calls'))
s['diagnostic_gate']=bool(s['timing_pass'] and s['freshness_pass'] and s.get('timeline_pass',False) and phase.get('isaac')==0 and not s['fatal_exception'] and s['callback_count_matches'] and s['two_updates_per_sample'])
(p/'split_summary.json').write_text(json.dumps(s,indent=2,allow_nan=False)); print(json.dumps(s,indent=2));raise SystemExit(0 if s['diagnostic_gate'] else 2)
