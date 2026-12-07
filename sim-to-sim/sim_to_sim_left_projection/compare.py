import os,json
from pathlib import Path
import numpy as np
from PIL import Image
from common import POINTS,CASES
out=Path(os.environ['OUT']); rows=[]; summaries={}
def load(e,n):
    a=np.asarray(Image.open(out/f'{e}_{n}.png').convert('RGB'),dtype=float)/255;assert a.shape==(720,1280,3);return a
def chroma(a):return np.minimum(a[:,:,0],a[:,:,2])-a[:,:,1]
for engine in ('isaac','mj'):
    base=chroma(load(engine,'baseline')); repeat=chroma(load(engine,'baseline_repeat')); noise=float(np.quantile(np.abs(repeat-base),.999)); threshold=max(.06,noise*3); engine_rows=[]
    for name,d in CASES.items():
        if d is None:continue
        signal=chroma(load(engine,name))-base; expected=name in ('near_in','mid','far_in'); marks=[]
        for u,v in POINTS:
            r=30; patch=signal[v-r:v+r+1,u-r:u+r+1]; yy,xx=np.where(patch>threshold); found=len(xx)>=50
            err=float(np.hypot(xx.mean()-r,yy.mean()-r)) if found else None
            marks.append(dict(u=u,v=v,visible=bool(found),pixels=int(len(xx)),error_px=err,pass_=bool(found and err<=2 if expected else not found)))
        # Out-of-frustum false positives anywhere, not just expected ROIs.
        total=int(np.count_nonzero(signal>threshold)); passed=all(m['pass_'] for m in marks) and (expected or total<50)
        rec=dict(engine=engine,case=name,depth=d,expected_visible=expected,detected=sum(m['visible'] for m in marks),total_signal_pixels=total,marks=marks,pass_=bool(passed));rows.append(rec);engine_rows.append(rec)
    summaries[engine]=dict(baseline_noise_q999=noise,threshold=threshold,pass_count=sum(r['pass_'] for r in engine_rows),total=5,pass_=bool(noise<=.03 and all(r['pass_'] for r in engine_rows)))
result=dict(scope='sampled synthetic marker projection and near/far visibility; no dense lens distortion or exact clipping plane certification',cases=rows,engines=summaries,projection_boundary_pass=all(v['pass_'] for v in summaries.values()),environment_approved=False)
(out/'projection_summary.json').write_text(json.dumps(result,indent=2));print(json.dumps(summaries,indent=2))
