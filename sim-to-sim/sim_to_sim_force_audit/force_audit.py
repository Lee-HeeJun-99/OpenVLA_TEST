import os,json,math
from pathlib import Path
import numpy as np
import mujoco as mj
out=Path(os.environ['OUT']); ref=json.loads(Path(os.environ['REF']).read_text()); names=ref['names']; targets=np.asarray(ref['targets']); rq=np.asarray([s['qpos'] for s in ref['samples']]); rt=np.asarray([s['time'] for s in ref['samples']]); assert np.allclose(rt,np.arange(1,len(rq)+1)/60,atol=1e-5,rtol=0)
results=[]
for hz in (60,600):
 for mode in ('step','ramp_200ms'):
  m=mj.MjModel.from_xml_path(os.environ['CANDIDATE']); m.opt.timestep=1/hz; m.opt.integrator=mj.mjtIntegrator.mjINT_IMPLICITFAST
  d=mj.MjData(m); key=mj.mj_name2id(m,mj.mjtObj.mjOBJ_KEY,'home'); assert key>=0; mj.mj_resetDataKeyframe(m,d,key)
  js=[mj.mj_name2id(m,mj.mjtObj.mjOBJ_JOINT,n) for n in names]; acts=[mj.mj_name2id(m,mj.mjtObj.mjOBJ_ACTUATOR,n+'_position') for n in names]; assert min(js+acts)>=0
  qa=m.jnt_qposadr[js]; va=m.jnt_dofadr[js]; d.qpos[qa]=ref['initial']; d.qvel[:]=0; d.qvel[va]=ref['initial_velocity']; d.ctrl[acts]=ref['initial']; d.qfrc_applied[:]=0
  for i,a in enumerate(acts):
   p,v=(1718873.375,57295.78125) if i<6 else (30000.,1000.); m.actuator_gainprm[a,0]=p; m.actuator_biasprm[a,1]=-p; m.actuator_biasprm[a,2]=-v
  mj.mj_forward(m,d)
  h=1/hz; n=hz//5; previous=np.asarray(ref['initial']); rows=[]; events=[]
  for k,target in enumerate(targets):
   changed=bool(np.any(np.abs(target-previous)>1e-10))
   for j in range(n):
    cmd=target if mode=='step' else previous+(target-previous)*(j+1)/n
    d.ctrl[acts]=cmd
    # Forward dynamics at pre-step state. No extra applied forces or state clipping.
    mj.mj_forward(m,d)
    q0=d.qpos[qa].copy(); v0=d.qvel[va].copy(); af=d.actuator_force[acts].copy(); gf=d.qfrc_actuator[va].copy(); bias=d.qfrc_bias[va].copy(); passive=d.qfrc_passive[va].copy(); con=d.qfrc_constraint[va].copy(); acc=d.qacc[va].copy()
    if changed and j<3:
     M=np.zeros((m.nv,m.nv));
     try: mj.mj_fullM(m,d,M)
     except TypeError: mj.mj_fullM(m,M,d.qM)
     # Conditional free response of full system to only arm actuator force.
     f=np.zeros(m.nv); f[va[:6]]=gf[:6]; coupling=np.linalg.solve(M,f)[va[6:]]
     events.append({'target_index':k,'substep':j,'time_before':float(d.time),'mass_matrix_robot':M[np.ix_(va,va)].tolist(),'mass_condition':float(np.linalg.cond(M)),'arm_only_free_finger_acceleration':coupling.tolist(),'qpos_before':q0.tolist(),'qvel_before':v0.tolist(),'actuator_force':af.tolist(),'generalized_actuator_force':gf.tolist(),'bias_force':bias.tolist(),'passive_force':passive.tolist(),'constraint_force':con.tolist(),'qacc_before':acc.tolist()})
    mj.mj_step(m,d); assert np.all(np.isfinite(d.qpos)) and np.all(np.isfinite(d.qvel)); assert abs(d.time-(k*n+j+1)*h)<1e-5
    rows.append(np.concatenate(([d.time],d.qpos[qa],d.qvel[va],cmd,af,gf,bias,passive,con,acc)))
   previous=target.copy()
  a=np.asarray(rows); q=a[:,1:9]; v=a[:,9:17]; cmd=a[:,17:25]; lim=m.jnt_range[js[6:]]; viol=np.maximum(np.maximum(lim[:,0]-q[:,6:],q[:,6:]-lim[:,1]),0)
  ix=np.arange(hz//60-1,len(q),hz//60); err=q[ix]-rq
  peak=int(np.argmax(np.max(np.abs(v[:,6:]),axis=1)))
  row={'hz':hz,'mode':mode,'warnings':sum(int(w.number) for w in d.warning),'finger_tracking_mm':float(1000*np.max(np.abs(q[:,6:]-cmd[:,6:]))),'finger_limit_violation_mm':float(1000*np.max(viol)),'finger_max_speed':float(np.max(np.abs(v[:,6:]))),'peak_speed_time':float(a[peak,0]),'peak_arm_actuator_force_Nm':float(np.max(np.abs(a[:,25:31]))),'peak_finger_actuator_force_N':float(np.max(np.abs(a[:,31:33]))),'arm_rmse_deg_vs_original_step_reference':np.rad2deg(np.sqrt(np.mean(err[:,:6]**2,axis=0))).tolist() if mode=='step' else None}
  np.savez_compressed(out/f'{mode}_{hz}.npz',time=a[:,0],qpos=q,qvel=v,target=cmd,actuator_force=a[:,25:33],generalized_actuator_force=a[:,33:41],bias_force=a[:,41:49],passive_force=a[:,49:57],constraint_force=a[:,57:65],qacc_before=a[:,65:73]); (out/f'{mode}_{hz}_events.json').write_text(json.dumps(events,indent=2,allow_nan=False)); results.append(row); print(row,flush=True)
  (out/'summary.json').write_text(json.dumps({'results':results,'note':'Pre-step forward audit adds mj_forward before mj_step. Ramp is diagnostic only, not paired with Isaac. Free acceleration excludes constraints and damping implicit integration; not actual next-step response.'},indent=2,allow_nan=False))
