import json,sys,statistics
from pathlib import Path
p=Path(sys.argv[1]); r=[x for x in json.loads((p/'samples.json').read_text()) if not x['warmup']]; s=[x for x in r if x['scheduled_capture']]; d={'measured_updates':len(r),'physics_steps_per_update':sorted(set(x['physics_steps'] for x in r)),'scheduled_count':len(s),'exact_exposure_sync_verified':False,'marker_visibility_requires_image_inspection':True}
for label,rows in [('all',r),('scheduled',s)]:
 out={}; d[label]=out
 for field in ['stamp','annotator_sha256','frame_rgb_sha256']:
  valid=[x for x in rows if field in x]; changes=[b['time_after'] for a,b in zip(valid,valid[1:]) if a[field]!=b[field]]; intervals=[b-a for a,b in zip(changes,changes[1:])]; out[field]={'valid':len(valid),'changes':len(changes),'median_change_interval':statistics.median(intervals) if intervals else None}
 if label=='scheduled': out['intervals_s']=[b['time_after']-a['time_after'] for a,b in zip(rows,rows[1:])]
(p/'summary.json').write_text(json.dumps(d,indent=2)); print(json.dumps(d,indent=2))
