import numpy as np
MASS=.15
G=9.81
# Wide, low puck suppresses tipping. Same shape in both engines.
HALF=np.array([.025,.025,.01])
PLACES={'table':[.85,-.4,.843029],'floor':[2.,2.,0.]}
# Push along +Y; table trial stays well inside top.
def trial(reset,read,step,dt,mode,repeat):
    reset(); rows=[]
    for _ in range(round(.6/dt)):step(0.)
    p0,q0,v0,w0=read(); p0=np.array(p0)
    if abs(v0[1])>.005 or abs(v0[2])>.005:raise RuntimeError('probe not settled')
    if mode=='dynamic':reset(velocity=.5,settled=True)
    n=round((3.0 if mode=='static' else .8)/dt)
    for k in range(n):
        f=MASS*G*min(1.5,.5*(k+1)*dt) if mode=='static' else 0.
        step(f);p,q,v,w=read();p=np.asarray(p);q=np.asarray(q);v=np.asarray(v);w=np.asarray(w)
        rows.append(dict(t=(k+1)*dt,force=f,p=p.tolist(),q=q.tolist(),v=v.tolist(),w=w.tolist(),dy=float(p[1]-p0[1])))
        if abs(p[1]-p0[1])>.18 or abs(p[2]-p0[2])>.012:break
        if mode=='static' and len(rows)>=3 and all(r['v'][1]>.02 and r['dy']>.001 for r in rows[-3:]):break
        if mode=='dynamic' and k*dt>.1 and abs(v[1])<.025:break
    a=np.array([r['v'][1] for r in rows]); t=np.array([r['t'] for r in rows]); z=np.array([r['p'][2] for r in rows]); tilt=max((np.linalg.norm(r['q'][1:3]) for r in rows),default=0)
    valid=bool(len(rows)>0 and np.max(np.abs(z-p0[2]))<.005 and tilt<.05)
    result=dict(mode=mode,repeat=repeat,settled_position=p0.tolist(),valid_geometry=valid,max_tilt_quaternion_xy=float(tilt),rows=rows,mu=None)
    if mode=='static' and len(rows)>=3 and all(r['v'][1]>.02 and r['dy']>.001 for r in rows[-3:]) and valid:
        result['mu']=rows[-3]['force']/(MASS*G);result['note']='operational breakaway threshold, not intrinsic material parameter'
    if mode=='dynamic':
        mask=(a>.08)&(a<.46)&(t>=dt)
        if mask.sum()>=5 and valid:
            slope,intercept=np.polyfit(t[mask],a[mask],1); pred=slope*t[mask]+intercept
            r2=1-np.sum((a[mask]-pred)**2)/max(1e-15,np.sum((a[mask]-a[mask].mean())**2));result.update(fit_count=int(mask.sum()),r2=float(r2),slope=float(slope))
            if slope<0 and r2>=.9:result['mu']=float(-slope/G)
    return result
