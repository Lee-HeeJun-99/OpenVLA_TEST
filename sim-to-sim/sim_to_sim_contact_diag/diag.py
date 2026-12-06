import os,json,math
from pathlib import Path
from collections import Counter
import numpy as np
import mujoco as mj
r=json.loads(Path(os.environ['REF']).read_text())
ref=np.asarray([s['qpos'] for s in r['samples']]); names=r['names']; results=[]
for label,kp,kv in [('A',30000,1000),('B',30000*180/math.pi,1000*180/math.pi)]:
 for hz in (60,120,500):
    m=mj.MjModel.from_xml_path(os.environ['CANDIDATE']); m.opt.timestep=1/hz
    d=mj.MjData(m); key=mj.mj_name2id(m,mj.mjtObj.mjOBJ_KEY,'home'); assert key>=0
    mj.mj_resetDataKeyframe(m,d,key)
    js=[mj.mj_name2id(m,mj.mjtObj.mjOBJ_JOINT,n) for n in names]; acts=[mj.mj_name2id(m,mj.mjtObj.mjOBJ_ACTUATOR,n+'_position') for n in names]; assert min(js+acts)>=0
    qa=m.jnt_qposadr[js]; va=m.jnt_dofadr[js]
    d.qpos[qa]=r['initial']; d.qvel[:]=0; d.qvel[va]=r['initial_velocity']; d.ctrl[acts]=r['initial']
    for i,a in enumerate(acts):
        p,v=(kp,kv) if i<6 else (30000,1000)
        m.actuator_gainprm[a,0]=p; m.actuator_biasprm[a,1]=-p; m.actuator_biasprm[a,2]=-v
    mj.mj_forward(m,d)
    samples=[]; contacts=Counter(); finger_events=[]; worst=0.; n=0
    for target in r['targets']:
        d.ctrl[acts]=target
        for _ in range(hz//5):
            mj.mj_step(m,d); n+=1
            assert np.all(np.isfinite(d.qpos)) and abs(d.time-n/hz)<1e-6
            # Refresh position-dependent contacts after integration for diagnostics.
            mj.mj_forward(m,d)
            pairs=[]
            for k in range(d.ncon):
                c=d.contact[k]; g1,g2=int(c.geom1),int(c.geom2)
                if min(g1,g2)<0: continue
                b1,b2=int(m.geom_bodyid[g1]),int(m.geom_bodyid[g2])
                pair=' / '.join(sorted([f'{mj.mj_id2name(m,mj.mjtObj.mjOBJ_BODY,b1)}:{mj.mj_id2name(m,mj.mjtObj.mjOBJ_GEOM,g1) or g1}',f'{mj.mj_id2name(m,mj.mjtObj.mjOBJ_BODY,b2)}:{mj.mj_id2name(m,mj.mjtObj.mjOBJ_GEOM,g2) or g2}']))
                contacts[pair]+=1; pairs.append({'pair':pair,'distance':float(c.dist)})
            q=d.qpos[qa].copy(); limits=m.jnt_range[js[6:]]; violation=float(np.max(np.maximum(np.maximum(limits[:,0]-q[6:],q[6:]-limits[:,1]),0)))
            row={'time':float(d.time),'qpos':q.tolist(),'qvel':d.qvel[va].tolist(),'actuator_force':d.actuator_force[acts].tolist(),'constraint_force':d.qfrc_constraint[va].tolist(),'bias_force':d.qfrc_bias[va].tolist(),'limit_violation_m':violation}
            if violation>worst:
                worst=violation; finger_events=[dict(row,contacts=pairs)]
            samples.append(row)
    t=np.array([s['time'] for s in samples]); q=np.array([s['qpos'] for s in samples]); rt=np.array([s['time'] for s in r['samples']]); # compare common 5Hz endpoints exactly, no interpolation
    ix=np.arange(hz//5-1,len(q),hz//5); ir=np.arange(11,len(ref),12); assert np.allclose(t[ix],rt[ir],atol=1e-5,rtol=0)
    err=q[ix]-ref[ir]; summary={'variant':label,'hz':hz,'warnings':[int(w.number) for w in d.warning],'arm_rmse_deg':np.rad2deg(np.sqrt(np.mean(err[:,:6]**2,axis=0))).tolist(),'finger_rmse_mm':(1000*np.sqrt(np.mean(err[:,6:]**2,axis=0))).tolist(),'finger_min_m':q[:,6:].min(0).tolist(),'finger_max_m':q[:,6:].max(0).tolist(),'max_limit_violation_mm':worst*1000,'contact_counts':dict(contacts),'worst_limit_event':finger_events,'samples':samples}
    results.append(summary); print({k:v for k,v in summary.items() if k not in ('samples','contact_counts','worst_limit_event')},flush=True)
Path(os.environ['DIAG'],'diagnostic.json').write_text(json.dumps({'status':'DIAGNOSTIC_ONLY','results':results},indent=2,allow_nan=False))
