import os,json,hashlib
from pathlib import Path
from PIL import Image
import numpy as np
out=Path(os.environ['OUT']); r={}; a={}
for p in out.glob('*.png'):
 try:
  z=np.asarray(Image.open(p).convert('RGB'),dtype=float)/255; assert z.shape==(720,1280,3); a[p.stem]=z; r[p.stem]={'mean_rgb':z.mean(axis=(0,1)).tolist(),'mean':float(z.mean()),'max':float(z.max()),'sha256':hashlib.sha256(p.read_bytes()).hexdigest()}
 except Exception as e:r[p.stem]={'error':repr(e)}
for name,z in a.items():
 for ref in ('baseline','white_dome','source_tint'):
  if ref in a:
   d=np.abs(z-a[ref]);r[name]['vs_'+ref]={'mae':float(d.mean()),'changed_fraction':float((d.max(axis=2)>0).mean())}
(out/'summary.json').write_text(json.dumps(r,indent=2))
