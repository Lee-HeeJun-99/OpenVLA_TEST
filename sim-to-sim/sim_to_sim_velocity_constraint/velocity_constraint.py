import os,json,time,math
from pathlib import Path
import numpy as np
import mujoco as mj
out=Path(os.environ['OUT']); ref=json.loads(Path(os.environ['REF']).read_text())
names=ref['names']; rq=np.array([s['qpos'] for s in ref['samples']]); rv=np.array([s['qvel'] for s in ref['samples']]); rt=np.array([s['time'] for s in ref['samples']]); targets=np.array(ref['targets']); assert len(rq)==12*len(targets) and np.allclose(rt,np.arange(1,len(rq)+1)/60,atol=1e-5,rtol=0)
results=[]
def save(name,obj): (out/name).write_text(json.dumps(obj,indent=2,allow_nan=False))
def setup(hz,integrator):
 m=mj.MjModel.from_xml_path(os.environ['CANDIDATE']); m.opt.timestep=1/hz; m.opt.integrator=getattr(mj.mjtIntegrator,integrator)
 d=mj.MjData(m); key=mj.mj_name2id(m,mj.mjtObj.mjOBJ_KEY,'home'); assert key>=0; mj.mj_resetDataKeyframe(m,d,key)
 js=[mj.mj_name2id(m,mj.mjtObj.mjOBJ_JOINT,n) for n in names]; acts=[mj.mj_name2id(m,mj.mjtObj.mjOBJ_ACTUATOR,n+'_position') for n in names]; assert min(js+acts)>=0
 qa=m.jnt_qposadr[js]; va=m.jnt_dofadr[js]; d.qpos[qa]=ref['initial']; d.qvel[:]=0; d.qvel[va]=ref['initial_velocity']; d.ctrl[acts]=ref['initial']
 for i,a in enumerate(acts):
  p,v=(1718873.375,57295.78125) if i<6 else (30000.,1000.)
  m.actuator_gainprm[a,0]=p; m.actuator_biasprm[a,1]=-p; m.actuator_biasprm[a,2]=-v
 mj.mj_forward(m,d); return m,d,js,acts,qa,va

from itertools import product

def bounded_force(v, J, lo, hi):
    # Local model v_next = v + J @ f. An active bound supplies
    # only the reaction force opposing violation of that bound.
    choices=[]
    for signs in product((-1,0,1),repeat=2):
        ids=np.flatnonzero(signs); f=np.zeros(2)
        if len(ids):
            rhs=np.array([lo[i] if signs[i]==-1 else hi[i] for i in ids])-v[ids]
            try: f[ids]=np.linalg.solve(J[np.ix_(ids,ids)],rhs)
            except np.linalg.LinAlgError: continue
        if any(signs[i]*f[i]>1e-7 for i in ids): continue
        pred=v+J@f
        if np.any(pred<lo-1e-7) or np.any(pred>hi+1e-7): continue
        choices.append(f)
    return min(choices,key=np.linalg.norm) if choices else None

criteria={'arm_rmse_deg':.1,'finger_max_tracking_mm':.5,'finger_max_limit_violation_mm':.1,'finger_max_speed_m_s':.21}
for mode,hz in [('baseline',60),('velocity',60),('velocity',120),('velocity',300),('velocity',600),('velocity_position',60),('velocity_position',120),('velocity_position',300),('velocity_position',600)]:
    start=time.monotonic()
    try:
        m,data,js,acts,qa,va=setup(hz,'mjINT_IMPLICITFAST')
        trial=mj.MjData(m); sig=int(mj.mjtState.mjSTATE_INTEGRATION)
        state=np.empty(mj.mj_stateSize(m,sig))
        h=1/hz; fv=va[6:]; fq=qa[6:]; limits=m.jnt_range[js[6:]].copy()
        qs=[]; vs=[]; fs=[]; unc=[]; works=[]; residuals=[]; failed=0; n=0; trial_steps=0
        def predict(f):
            global trial_steps
            mj.mj_setState(m,trial,state,sig)
            trial.qfrc_applied[fv]=f
            mj.mj_step(m,trial); trial_steps+=1
            if abs(trial.time-data.time-h)>1e-6 or not np.all(np.isfinite(trial.qvel)):
                raise RuntimeError('Trial step invalid')
            return trial.qvel[fv].copy(),trial.qpos[fq].copy()
        for target in targets:
            data.ctrl[acts]=target
            for _ in range(hz//5):
                data.qfrc_applied[:]=0
                f=np.zeros(2); old=data.qpos[fq].copy()
                lo=np.full(2,-.2); hi=np.full(2,.2)
                if mode=='velocity_position':
                    # Allow only existing screening tolerance, not state clipping.
                    lo=np.maximum(lo,(limits[:,0]-.0001-old)/h)
                    hi=np.minimum(hi,(limits[:,1]+.0001-old)/h)
                if np.any(lo>hi):
                    failed+=1; lo=np.full(2,-.2); hi=np.full(2,.2)
                if mode!='baseline':
                    mj.mj_getState(m,data,state,sig)
                    v0,_=predict(f); v=v0.copy()
                    if np.any(v<lo-1e-7) or np.any(v>hi+1e-7):
                        for iteration in range(5):
                            J=np.column_stack([(predict(f+np.eye(2)[i]*1.)[0]-v) for i in range(2)])
                            if not np.all(np.isfinite(J)): break
                            candidate=bounded_force(v-J@f,J,lo,hi)
                            if candidate is None: break
                            if np.linalg.norm(candidate)>1e6: break  # diagnostic abort, not a force limit
                            f=candidate; v,_=predict(f)
                            if np.all(v>=lo-1e-6) and np.all(v<=hi+1e-6): break
                        if np.any(v<lo-1e-6) or np.any(v>hi+1e-6): failed+=1
                    unc.append(v0)
                else:
                    unc.append(np.zeros(2))
                data.qfrc_applied[fv]=f
                mj.mj_step(m,data); n+=1
                q=data.qpos[qa].copy(); v=data.qvel[va].copy()
                if not np.all(np.isfinite(q)) or not np.all(np.isfinite(v)) or abs(data.time-n/hz)>1e-5:
                    raise RuntimeError('Actual step invalid')
                qs.append(q); vs.append(v); fs.append(f.copy())
                works.append(f*(q[6:]-old))
                residuals.append(np.maximum(np.maximum(lo-v[6:],v[6:]-hi),0))
        q=np.array(qs); v=np.array(vs); f=np.array(fs); work=np.array(works)
        ix=np.arange(hz//60-1,len(q),hz//60); assert len(ix)==len(rq)
        err=q[ix]-rq; hold=np.repeat(targets[:,6:],hz//5,axis=0)
        viol=np.maximum(np.maximum(limits[:,0]-q[:,6:],q[:,6:]-limits[:,1]),0)
        row={'mode':mode,'hz':hz,'steps':n,'warnings':sum(int(w.number) for w in data.warning),
             'arm_rmse_deg':np.rad2deg(np.sqrt(np.mean(err[:,:6]**2,axis=0))).tolist(),
             'finger_rmse_mm':(1000*np.sqrt(np.mean(err[:,6:]**2,axis=0))).tolist(),
             'finger_max_tracking_mm':float(1000*np.max(np.abs(q[:,6:]-hold))),
             'finger_max_limit_violation_mm':float(1000*np.max(viol)),
             'finger_max_speed_m_s':float(np.max(np.abs(v[:,6:]))),
             'reaction_peak_N':float(np.max(np.abs(f))),
             'reaction_work_J':float(work.sum()),
             'reaction_positive_work_J':float(np.maximum(work,0).sum()),
             'reaction_active_steps':int(np.count_nonzero(np.any(np.abs(f)>1e-8,axis=1))),
             'constraint_iteration_failures':failed,'actual_constraint_residual_m_s':float(np.max(residuals)),
             'trial_steps':trial_steps,'elapsed_wall_s':time.monotonic()-start}
        row['screen_pass']=bool(row['warnings']==0 and failed==0 and max(row['arm_rmse_deg'])<=.1 and row['finger_max_tracking_mm']<=.5 and row['finger_max_limit_violation_mm']<=.1 and row['finger_max_speed_m_s']<=.21)
        np.savez_compressed(out/f'{mode}_{hz}.npz',qpos=q,qvel=v,time=np.arange(1,n+1)/hz,reaction_N=f,unconstrained_predicted_velocity=np.array(unc),reaction_work_J=work,constraint_residual=np.array(residuals))
    except Exception as e:
        row={'mode':mode,'hz':hz,'error':str(e),'screen_pass':False}
    results.append(row)
    save('summary.json',{'criteria':criteria,'results':results,'note':'Experimental predictive generalized reaction force, not verified PhysX equivalence. No qpos/qvel overwrite after initialization. Baseline unconstrained predicted velocity array is a zero placeholder. Positive work and residuals must be inspected separately from screen_pass.'})
    print(row,flush=True)
if any('error' in r for r in results): raise RuntimeError('One or more conditions failed to execute; inspect summary')
