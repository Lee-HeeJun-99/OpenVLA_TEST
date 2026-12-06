import json,os
from pathlib import Path
import numpy as np
p=Path(os.environ['OUT']); d=json.loads((p/'aov_metrics.json').read_text())
r={}
for name,rows in d.items():
 h=rows.get('HdrColor',{}); l=rows.get('LdrColor',{})
 r[name]={'hdr_float': 'dtype' in h and np.issubdtype(np.dtype(h['dtype']),np.floating),'hdr_finite':h.get('finite_fraction'),'hdr_max':h.get('max'),'ldr_dtype':l.get('dtype'),'available':[k for k,v in rows.items() if 'dtype' in v]}
print(json.dumps(r,indent=2)); (p/'capture_check.json').write_text(json.dumps(r,indent=2))
# A floating buffer alone does not establish a scene-linear HDR stage.
assert len(d)==16, len(d)
assert all(v['hdr_float'] and v['hdr_finite']==1 for v in r.values()), 'HDR acquisition blocked or invalid; inspect per-AOV errors'
