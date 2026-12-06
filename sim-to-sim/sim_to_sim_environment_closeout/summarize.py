import os,json
from pathlib import Path
import numpy as np
from PIL import Image
p=Path(os.environ['RESPONSE_DIR']); report={}
if (p/'baseline.png').exists():
 a=np.asarray(Image.open(p/'baseline.png')).astype(float); report['filament']={}
 for n in ['intensity','roughness','metallic']:
  if (p/(n+'.png')).exists():
   b=np.asarray(Image.open(p/(n+'.png'))).astype(float); e=np.abs(a-b); report['filament'][n]={'mae':float(e.mean()/255),'changed_pixel_fraction':float(np.any(e>0,axis=2).mean())}
if (p/'sync.json').exists():
 rows=json.loads((p/'sync.json').read_text())['samples']; report['sync']={'physics_step_counts':sorted(set(r['physics_steps'] for r in rows)),'cameras':{}}
 for n in rows[0]['camera']:
  vals=[(r['timeline_after'],r['camera'][n].get('stamp_s')) for r in rows]; valid=[(t,s) for t,s in vals if s is not None]; fresh=[(t,s) for i,(t,s) in enumerate(valid) if i and s>valid[i-1][1]]
  intervals=np.diff([s for t,s in fresh]); report['sync']['cameras'][n]={'valid':len(valid),'fresh':len(fresh),'median_stamp_interval_s':float(np.median(intervals)) if len(intervals) else None,'timeline_minus_stamp_range_s':[min(t-s for t,s in valid),max(t-s for t,s in valid)] if valid else None,'exact_exposure_state_sync_verified':False}
(p/'summary.json').write_text(json.dumps(report,indent=2))
