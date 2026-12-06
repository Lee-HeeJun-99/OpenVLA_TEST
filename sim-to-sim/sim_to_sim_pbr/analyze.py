import os,json,hashlib
from pathlib import Path
import numpy as np
from PIL import Image
out=Path(os.environ['OUT']); cases=['baseline','repeat','intensity','roughness','metallic']; report={}
for backend in ['filament','classic']:
 arr={}; result={}
 for c in cases:
  p=out/f'{backend}_{c}.png'
  try:
   a=np.array(Image.open(p).convert('RGB')); assert a.shape==(720,1280,3),a.shape; assert a.std()>1,'constant image'; arr[c]=a.astype(float)/255
   result[c]={'status':'RENDERED','sha256':hashlib.sha256(p.read_bytes()).hexdigest(),'std':float(a.std())}
  except Exception as e: result[c]={'status':'BLOCKED_OR_INVALID','error':repr(e)}
 if 'baseline' in arr and 'repeat' in arr:
  noise=float(np.abs(arr['baseline']-arr['repeat']).mean())
  for c in cases[1:]:
   if c not in arr: continue
   delta=np.abs(arr[c]-arr['baseline']); mae=float(delta.mean()); result[c].update(mae=mae,changed_pixel_fraction=float(np.mean(np.max(delta,axis=2)>0)),above_repeat_noise=bool(mae>max(1e-5,10*noise)))
  report[backend]={'repeat_mae':noise,'cases':result,'pbr_response_pass':all(result[c].get('above_repeat_noise',False) for c in cases[2:]) if backend=='filament' else None}
 else: report[backend]={'cases':result,'pbr_response_pass':False if backend=='filament' else None}
(out/'summary.json').write_text(json.dumps(report,indent=2)); print(json.dumps(report,indent=2))
