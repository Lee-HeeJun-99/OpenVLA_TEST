import os,json
from pathlib import Path
from PIL import Image
import numpy as np
out=Path(os.environ['OUT']); a={}; r={}
for c in ('baseline','repeat','dome_probe','dome_half','exposure_probe','linear_probe'):
 try:
  z=np.asarray(Image.open(out/(c+'.png')).convert('RGB'),dtype=float)/255; assert z.shape==(720,1280,3); a[c]=z
  r[c]={'status':'RENDERED','mean':float(z.mean()),'max':float(z.max())}
 except Exception as e: r[c]={'status':'BLOCKED','error':repr(e)}
if 'baseline' in a:
 for c,z in a.items():
  d=np.abs(z-a['baseline']); r[c].update(mae=float(d.mean()),changed_fraction=float((d.max(axis=2)>0).mean()))
(out/'summary.json').write_text(json.dumps(r,indent=2))
