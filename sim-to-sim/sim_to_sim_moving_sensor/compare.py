import json,sys
from pathlib import Path
import numpy as np
from PIL import Image
p=Path(sys.argv[1]); read=lambda n:json.loads((p/n).read_text())
def predict(s,K,pt):
    T=np.asarray(s['camera_matrix']); v=T[:3,:3].T@(pt-T[:3,3]); z=-v[2]
    if z<=0: return None
    return np.array([K[0,0]*v[0]/z+K[0,2],-K[1,1]*v[1]/z+K[1,2]])
def evaluate(kind):
    rows=read(kind+'_frames.json'); c=read(kind+'_config.json'); K=np.array(c['K']); pt=np.array(c['marker_world']); out=[]
    for x in rows:
        a=np.asarray(Image.open(p/x['image']).convert('RGB'),dtype=np.int16); m=(a[:,:,0]-a[:,:,1]>45)&(a[:,:,2]-a[:,:,1]>45); y,z=np.where(m); expected=predict(x['state'],K,pt)
        observed=np.array([np.median(z),np.median(y)]) if len(y)>=20 else None
        out.append(dict(frame_id=x['frame_id'],pixels=len(y),observed=observed.tolist() if observed is not None else None,expected=expected.tolist() if expected is not None else None,error_px=float(np.linalg.norm(observed-expected)) if observed is not None and expected is not None else None))
    valid=[x for x in out if x['error_px'] is not None]; t=np.array([x['time'] for x in rows]); q=np.array([x['state']['qpos'] for x in rows]); err=np.array([x['error_px'] for x in valid]); span=float(np.ptp(q[:,0])*180/np.pi); pred=np.array([x['expected'] for x in valid]); obs=np.array([x['observed'] for x in valid]);
    # Report raw and first-frame-offset residual separately; no fit to timing.
    residual=obs-pred if len(valid) else np.empty((0,2)); corrected=np.linalg.norm(residual-residual[0],axis=1) if len(valid) else np.array([])
    lags=[]
    if kind=='isaac':
        h={x['tick']:x['state'] for x in read('isaac_history.json')}
        for lag in range(13):
            e=[]
            for x,v in zip(rows,out):
                if v['observed'] is None or x['tick']-lag not in h: continue
                y=predict(h[x['tick']-lag],K,pt)
                if y is not None: e.append(float(np.linalg.norm(np.array(v['observed'])-y)))
            lags.append(dict(ticks=lag,count=len(e),rmse_px=float(np.sqrt(np.mean(np.square(e)))) if e else None))
    result=dict(frames=len(rows),visible=len(valid),joint1_span_deg=span,max_schedule_error_s=float(np.max(np.abs(t-np.arange(len(t))/10))),max_interval_error_s=float(np.max(np.abs(np.diff(t)-.1))),projection_rmse_px=float(np.sqrt(np.mean(err**2))) if len(err) else None,projection_max_px=float(np.max(err)) if len(err) else None,offset_corrected_rmse_px=float(np.sqrt(np.mean(corrected**2))) if len(corrected) else None,marker_motion_span_px=float(np.linalg.norm(np.ptp(obs,axis=0))) if len(obs) else None,fresh_metadata=sum(x.get('fresh_metadata',False) for x in rows) if kind=='isaac' else None,lag_scan=lags)
    (p/(kind+'_projection.json')).write_text(json.dumps(out,indent=2,allow_nan=False)); return result,rows
a,ar=evaluate('isaac'); b,br=evaluate('mujoco'); clock=max(abs(x['time']-y['time']) for x,y in zip(ar,br)); result=dict(isaac=a,mujoco=b,max_relative_time_error_s=clock,clock_pass=all(x['frames']==100 and x['max_schedule_error_s']<=.001 and x['max_interval_error_s']<=.001 for x in [a,b]) and clock<=.001,notes=['Projection residual is an indirect moving-state check, not exact exposure proof.','Fixed world marker is placed independently in each simulator; do not compare RGB or motion between engines.','No gains changed. MuJoCo uses held 60 Hz target with 600 Hz physics.','Raw projection errors may include calibration, scene transform or segmentation bias. Review lag scan and motion span before declaring sync.'])
(p/'comparison.json').write_text(json.dumps(result,indent=2,allow_nan=False)); print(json.dumps(result,indent=2))
