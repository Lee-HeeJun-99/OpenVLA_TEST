import os,json,time,math
from pathlib import Path
import numpy as np
import mujoco as mj
out=Path(os.environ['OUT']); ref=json.loads(Path(os.environ['REF']).read_text()); usd=json.loads(Path(__file__).with_name('usd_reference.json').read_text())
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
m,d,js,acts,qa,va=setup(60,'mjINT_IMPLICITFAST'); audit={}
for n,b in usd['bodies'].items():
 i=mj.mj_name2id(m,mj.mjtObj.mjOBJ_BODY,n); assert i>=0
 audit[n]={'usd':b,'mujoco':{'mass':float(m.body_mass[i]),'com':m.body_ipos[i].tolist(),'principal_inertia':m.body_inertia[i].tolist(),'principal_axes_wxyz':m.body_iquat[i].tolist()},'mass_abs_error_kg':abs(float(m.body_mass[i])-b['mass']),'com_abs_error_m':float(np.linalg.norm(m.body_ipos[i]-b['centerOfMass'])),'sorted_principal_inertia_max_error':float(np.max(np.abs(np.sort(m.body_inertia[i])-np.sort(b['diagonalInertia']))))}
save('audit.json',{'bodies':audit,'joints':{n:{'usd':usd['joints'][n],'armature':float(m.dof_armature[v]),'damping':float(m.dof_damping[v]),'frictionloss':float(m.dof_frictionloss[v]),'limit_solref':m.jnt_solref[j].tolist(),'limit_solimp':m.jnt_solimp[j].tolist()} for n,j,v in zip(names,js,va)},'note':'Static local mass properties only; principal axis frame and runtime inertia not yet validated.'})

# Linearized backward-Euler position feedback candidate.
# F(q_n,v_n) is unchanged by the compensation; velocity derivative
# receives -h*Kp. This is a candidate discretization, not PhysX emulation.
for mode in ['baseline','implicit_position']:
 for hz in ([60,2400] if mode=='baseline' else [60,120,300,600,1200,2400]):
  start=time.monotonic()
  try:
   m,d,js,acts,qa,va=setup(hz,'mjINT_IMPLICITFAST'); h=1/hz
   kp=np.array([1718873.375]*6+[30000.]*2); kd=np.array([57295.78125]*6+[1000.]*2)
   assert np.allclose(m.actuator_gear[acts,0],1) and np.allclose(m.actuator_gear[acts,1:],0)
   assert not np.any(m.actuator_forcelimited[acts]), 'Compensation assumes no actuator force clipping'
   assert np.array_equal(m.actuator_trnid[acts,0],js), 'Unexpected transmission'
   if mode=='implicit_position': m.actuator_biasprm[acts,2]=-(kd+h*kp)
   qs=[]; vs=[]; limits=m.jnt_range[js[6:]]; n=0
   for target in targets:
    d.ctrl[acts]=target
    for _ in range(hz//5):
     if mode=='implicit_position': d.qfrc_applied[va]=h*kp*d.qvel[va]
     mj.mj_step(m,d); n+=1
     q=d.qpos[qa].copy(); v=d.qvel[va].copy(); assert np.all(np.isfinite(q)) and np.all(np.isfinite(v)) and abs(d.time-n/hz)<1e-5
     qs.append(q); vs.append(v)
   q=np.array(qs); v=np.array(vs); ix=np.arange(hz//60-1,len(q),hz//60); assert len(ix)==len(rq)
   err=q[ix]-rq; viol=np.maximum(np.maximum(limits[:,0]-q[:,6:],q[:,6:]-limits[:,1]),0); hold=np.repeat(targets[:,6:],hz//5,axis=0)
   row={'mode':mode,'hz':hz,'steps':n,'warnings':sum(int(w.number) for w in d.warning),'arm_rmse_deg':np.rad2deg(np.sqrt(np.mean(err[:,:6]**2,axis=0))).tolist(),'finger_rmse_mm':(1000*np.sqrt(np.mean(err[:,6:]**2,axis=0))).tolist(),'finger_max_tracking_mm':float(1000*np.max(np.abs(q[:,6:]-hold))),'finger_max_limit_violation_mm':float(1000*np.max(viol)),'finger_max_speed_m_s':float(np.max(np.abs(v[:,6:]))),'arm_max_speed_rad_s':np.max(np.abs(v[:,:6]),axis=0).tolist(),'elapsed_wall_s':time.monotonic()-start}
   row['screen_pass']=bool(row['warnings']==0 and max(row['arm_rmse_deg'])<=.1 and row['finger_max_tracking_mm']<=.5 and row['finger_max_limit_violation_mm']<=.1 and row['finger_max_speed_m_s']<=.21)
   np.savez_compressed(out/f'{mode}_{hz}.npz',qpos=q,qvel=v,time=np.arange(1,n+1)/hz)
  except Exception as e: row={'mode':mode,'hz':hz,'error':str(e),'screen_pass':False}
  results.append(row); save('summary.json',{'criteria':{'arm_rmse_deg':.1,'finger_max_tracking_mm':.5,'finger_max_limit_violation_mm':.1,'finger_max_speed_m_s':.21},'results':results,'note':'Candidate linearized implicit position feedback; no clipping or gain fitting. Compensation must be interpreted together with actuator force.'}); print(row,flush=True)
if any('error' in r for r in results): raise RuntimeError('One or more conditions failed to execute; inspect summary')
