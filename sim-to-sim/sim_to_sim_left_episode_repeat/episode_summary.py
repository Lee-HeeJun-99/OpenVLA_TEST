import os,json,math
from pathlib import Path
import numpy as np
root=Path(os.environ['OUT']); result={}
def read(p,n,d):
 f=p/n; return json.loads(f.read_text()) if f.exists() else d
def dist(a,b): return math.dist(a,b) if a is not None and b is not None else None
def count(errors):
 valid=[x for x in errors if x is not None];return dict(samples=len(errors),detected=len(valid),within_5px=sum(x<=5 for x in valid),rmse_px=math.sqrt(sum(x*x for x in valid)/len(valid)) if valid else None)
for case,U in [(f'phase{i+1}',2) for i in range(int(os.environ.get('S2S_EPISODES','10')))]:
 p=root/case; f=p/'isaac_frames.jsonl'; rows=[json.loads(l) for l in f.read_text().splitlines()] if f.exists() else []; end=read(p,'isaac_end.json',{}); phase=read(p,'phase_exit_codes.json',{}); stages=read(p,'stage_records.json',[]); updates=read(p,'update_records.json',[])
 s=dict(frames=len(rows),end=end,phase=phase,final_marker=count([r['marker_error_px'] for r in rows]),previous_marker=count([dist(r['marker_observed_px'],q['marker_expected_px']) for q,r in zip(rows,rows[1:])]),deadline_misses=sum(r['completion_ms']>100 for r in rows),duplicates=sum(r['adjacent_duplicate'] for r in rows),fresh_metadata=sum(r['fresh_metadata'] for r in rows),stage_marker={})
 for j in range(U):
  sr=[x for x in stages if len(x['updates'])>j]; s['stage_marker'][str(j+1)]=dict(current=count([dist(x['updates'][j]['observed_px'],x['expected_px']) for x in sr]),previous=count([dist(x['updates'][j]['observed_px'],q['expected_px']) for q,x in zip(sr,sr[1:])]))
 s['max_sim_error_s']=max((abs(r['sim_elapsed']-i*.1) for i,r in enumerate(rows)),default=None); s['max_render_error_s']=max((abs(r['render_elapsed']-i*.1) for i,r in enumerate(rows) if r['render_elapsed'] is not None),default=None);s['max_timeline_error_s']=max((r['timeline_absolute_error_s'] for r in rows),default=None)
 cal=read(p,'phase_calibration.json',{}); s['phase_calibration']=cal
 s['physics_pass']=bool(cal.get('confirmed') is True and end.get('phase_confirmed') is True and cal.get('extra_updates') in (0,1) and len(rows)==500 and [r['frame'] for r in rows]==list(range(500)) and all(r['tick']==42+6*i for i,r in enumerate(rows)) and end.get('physics_ticks')==end.get('manual_physics_calls')==3036 and end.get('render_calls')==U*506+cal['extra_updates'] and s['max_sim_error_s']<=.001 and s['max_timeline_error_s']<=.001)
 log=root/'isaac.log'; s['fatal_exception']=not log.exists() or 'A0509_CONTROL_FATAL_EXCEPTION' in log.read_text(errors='replace')
 s['content_pass']=bool(len(rows)==500 and s['fresh_metadata']==500 and s['duplicates']==0 and s['final_marker']['within_5px']==500 and s['final_marker']['rmse_px']<=3 and all(r['marker_in_view'] and r['marker_candidates']==1 for r in rows) and all(r['render_elapsed'] is not None for r in rows) and s['max_render_error_s']<=.001)
 s['reset']=read(p,'reset_check.json',{}); s['diagnostic_pass']=bool(s['reset'].get('passed') and s['physics_pass'] and s['content_pass'] and phase.get('isaac')==0 and not s['fatal_exception']); s['wall_elapsed_s']=end.get('wall_elapsed_s'); s['completion_p95_ms']=float(np.percentile([r['completion_ms'] for r in rows],95)) if rows else None
 result[case]=s
out=dict(cases=result,all_diagnostic_pass=all(s['diagnostic_pass'] for s in result.values()),environment_final_approved=False,exact_exposure_timestamp_verified=False,reset_scope='same-process explicit joint/object state restore; solver cache not verified',mujoco_retested=False,deadline_gate='reported only for offline diagnostic')
(root/'isaac_repeat_summary.json').write_text(json.dumps(out,indent=2,allow_nan=False));print(json.dumps(out,indent=2));raise SystemExit(0 if out['all_diagnostic_pass'] else 2)
