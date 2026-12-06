"""Independent visual marker comparison on Isaac; do not infer exact exposure timing from metadata alone."""
import json,sys,hashlib
from pathlib import Path
import numpy as np
from scipy.ndimage import label, find_objects
from PIL import Image
root=Path(sys.argv[1]); p=root/'sync_isaac'; cfg=json.loads((p/'isaac_config.json').read_text()); rows=json.loads((p/'isaac_frames.json').read_text()); hist={r['tick']:r for r in json.loads((p/'isaac_history.json').read_text())}; K=np.asarray(cfg['K'],float)
def predict(r):
    T=np.asarray(r['state']['camera_matrix']); R=T[:3,:3]/np.linalg.norm(T[:3,:3],axis=0); v=R.T@(np.asarray(r['marker_world'])-T[:3,3]); z=-v[2]
    return np.array([K[0,0]*v[0]/z+K[0,2],-K[1,1]*v[1]/z+K[1,2]]) if z>.05 else None
def find(a):
    # Blind detector: never use the expected marker position to choose a component.
    a=a.astype(np.int16); mask=(a[:,:,0]-a[:,:,1]>35)&(a[:,:,2]-a[:,:,1]>35)
    l,n=label(mask); counts=np.bincount(l.ravel()); candidates=[]
    for i,sl in enumerate(find_objects(l),1):
        if sl is None: continue
        area=int(counts[i]); h=sl[0].stop-sl[0].start; w=sl[1].stop-sl[1].start
        if not (350<=area<=2200 and 16<=h<=65 and 16<=w<=65 and .55<=w/h<=1.8 and area/(w*h)>=.45): continue
        yy,xx=np.where(l[sl]==i); candidates.append((np.array([np.median(xx)+sl[1].start,np.median(yy)+sl[0].start]),area))
    return (candidates[0][0],candidates[0][1],len(candidates)) if len(candidates)==1 else (None,int(mask.sum()),len(candidates))
res=[]; lags={i:[] for i in range(13)}
for row in rows:
    a=np.asarray(Image.open(p/row['image']).convert('RGB')); assert hashlib.sha256(a.tobytes()).hexdigest()==row['sha256']; obs,n,ncand=find(a); pred=predict(row); in_view=bool(pred is not None and 35<=pred[0]<1245 and 35<=pred[1]<685); err=float(np.linalg.norm(obs-pred)) if obs is not None and in_view else None
    res.append(dict(frame=row['frame_id'],tick=row['tick'],marker_code=row['marker_code'],expected=pred.tolist() if pred is not None else None,observed=obs.tolist() if obs is not None else None,error_px=err,pixels=n,plausible_components=ncand,expected_in_safe_view=in_view))
    if obs is not None:
        for lag in lags:
            h=hist.get(row['tick']-lag)
            if h:
                q=predict(h)
                if q is not None: lags[lag].append(float(np.linalg.norm(obs-q)))
err=[r['error_px'] for r in res if r['error_px'] is not None]; t=np.array([r['time'] for r in rows]); tick=np.array([r['tick'] for r in rows]); q=np.array([r['state']['qpos'] for r in rows]); scans=[dict(lag_ticks=i,count=len(v),rmse_px=float(np.sqrt(np.mean(np.square(v)))) if v else None) for i,v in lags.items()]; best=min((x for x in scans if x['rmse_px'] is not None and x['count']==len(err)),key=lambda x:x['rmse_px'],default=None)
r=dict(frames=len(rows),fresh_metadata=sum(bool(x['fresh_metadata']) for x in rows),unique_metadata=len(set(x['stamp'] for x in rows)),visible=len(err),within_5px=sum(e<=5 for e in err),rmse_px=float(np.sqrt(np.mean(np.square(err)))) if err else None,max_error_px=max(err) if err else None,max_schedule_error_s=float(np.max(np.abs(t-np.arange(len(t))*.1))),max_interval_error_s=float(np.max(np.abs(np.diff(t)-.1))) if len(t)>1 else None,tick_spacing_6=bool(np.all(np.diff(tick)==6)),joint1_span_deg=float(np.ptp(q[:,0])*180/np.pi),lag_scan=scans,best_lag=best,scope='Per-physics-tick visual marker and camera pose projection check. Same-tick evidence is not an exact GPU exposure timestamp.')
r['expected_in_safe_view']=sum(x['expected_in_safe_view'] for x in res); r['ambiguous_frames']=sum(x['plausible_components']>1 for x in res)
preflight=[]
for row in json.loads((p/'preflight.json').read_text()):
    a=np.asarray(Image.open(p/row['image']).convert('RGB')); assert hashlib.sha256(a.tobytes()).hexdigest()==row['sha256']
    obs,n,ncand=find(a); pred=predict(row); err=float(np.linalg.norm(obs-pred)) if obs is not None and pred is not None else None
    preflight.append(dict(code=row['marker_code'],expected=pred.tolist() if pred is not None else None,observed=obs.tolist() if obs is not None else None,error_px=err,components=ncand,pixels=n))
assert sorted(x['code'] for x in preflight)==list(range(len(cfg['marker_grid'])))
r['preflight_count']=len(preflight); r['preflight_within_5px']=sum(x['error_px'] is not None and x['error_px']<=5 for x in preflight)
r['preflight_pass']=bool(len(preflight)==20 and r['preflight_within_5px']==20)
(p/'preflight_projection.json').write_text(json.dumps(preflight,indent=2))
r['pass']=bool(r['preflight_pass'] and r['expected_in_safe_view']==100 and r['ambiguous_frames']==0 and r['frames']==100 and r['fresh_metadata']==100 and r['unique_metadata']==100 and r['visible']==100 and r['within_5px']==100 and r['rmse_px']<=3 and r['max_schedule_error_s']<=.001 and r['max_interval_error_s']<=.001 and r['tick_spacing_6'] and r['joint1_span_deg']>=1 and best is not None and best['lag_ticks']==0)
(p/'projection.json').write_text(json.dumps(res,indent=2)); (p/'summary.json').write_text(json.dumps(r,indent=2)); print(r,flush=True); raise SystemExit(0 if r['pass'] else 2)
