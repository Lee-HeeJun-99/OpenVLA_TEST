import os,json
from pathlib import Path
import numpy as np
import mujoco as mj
assert mj.__version__.startswith('3.15.'), mj.__version__
out=Path(os.environ['RESPONSE_DIR']);r=json.loads((out/'isaac_grasp.json').read_text()); samples=r['samples']; names=r['names']; commands=np.asarray([x['command'] for x in samples]); ref=np.asarray([x['qpos'] for x in samples]);times=np.asarray([x['time'] for x in samples]); phases=np.asarray([x['phase'] for x in samples]); expected=np.arange(1,len(samples)+1)/60
assert len(r['physics_ticks'])==len(samples) and np.allclose(r['physics_ticks'],1/60,atol=1e-6,rtol=0) and np.allclose(times,expected,atol=.002,rtol=0)
refcube=np.asarray([x['objects']['Cube_7cm'][0] for x in samples]); start=np.asarray(r['initial_objects']['Cube_7cm'][0]); hold=phases=='final_hold'; assert hold.sum()==60
results=[]
import csv

for mode in ['linear','hold']:
 for friction_mode in ['mu05_gap0_before_close_raw','mu05_gap0_before_close_corrected','mu05_gap0_before_lift_raw','mu05_gap0_before_lift_corrected']:
  m=mj.MjModel.from_xml_path(os.environ['CANDIDATE']);m.opt.timestep=1/600;m.opt.integrator=mj.mjtIntegrator.mjINT_IMPLICITFAST;d=mj.MjData(m)
  def id(kind,name):
   i=mj.mj_name2id(m,kind,name); assert i>=0,name; return i
  mj.mj_resetDataKeyframe(m,d,id(mj.mjtObj.mjOBJ_KEY,'home'))
  js=[id(mj.mjtObj.mjOBJ_JOINT,n) for n in names];acts=[id(mj.mjtObj.mjOBJ_ACTUATOR,n+'_position') for n in names];qa=m.jnt_qposadr[js];va=m.jnt_dofadr[js];d.qpos[qa]=r['initial'];d.qvel[:]=0;d.qvel[va]=r['initial_velocity'];d.ctrl[acts]=r['initial']
  for n,(p,q) in r['initial_objects'].items():
   j=id(mj.mjtObj.mjOBJ_JOINT,n+'_free');a=m.jnt_qposadr[j];d.qpos[a:a+7]=np.r_[p,q]
  for i,a in enumerate(acts):
   p,v=(1718873.375,57295.78125) if i<6 else (30000.,1000.);m.actuator_gainprm[a,0]=p;m.actuator_biasprm[a,1]=-p;m.actuator_biasprm[a,2]=-v
  cube=id(mj.mjtObj.mjOBJ_BODY,'Cube_7cm'); fingers={id(mj.mjtObj.mjOBJ_BODY,n):n for n in ['tool1_1','tool1_2']};mj.mj_forward(m,d)
  label=mode+'_'+friction_mode
  if True:
   targets=set(fingers)|{id(mj.mjtObj.mjOBJ_BODY,n) for n in r['initial_objects']}
   for g in range(m.ngeom):
    if int(m.geom_bodyid[g]) in targets and (m.geom_contype[g] or m.geom_conaffinity[g]):
     m.geom_friction[g,0]=0.5
     m.geom_margin[g]=0.0
     m.geom_gap[g]=0.00545 if 'gap545' in friction_mode else 0.0
     if 'tc010' in friction_mode: m.geom_solref[g,0]=0.010
     if 'tc005' in friction_mode: m.geom_solref[g,0]=0.005
   mj.mj_forward(m,d)
  # Restart from recorded physical state immediately before selected phase.
  k0=next(i for i,s in enumerate(samples) if s['phase']==('close' if 'before_close' in friction_mode else 'lift'))
  snap=samples[k0-1]; d.qpos[qa]=snap['qpos']; d.qvel[:]=0; d.qvel[va]=snap['qvel']; d.ctrl[acts]=snap['command']
  for n,(p,q) in snap['objects'].items():
   a=m.jnt_qposadr[id(mj.mjtObj.mjOBJ_JOINT,n+'_free')]; d.qpos[a:a+7]=np.r_[p,q]; d.qpos[a+3:a+7]/=np.linalg.norm(d.qpos[a+3:a+7])
  mj.mj_forward(m,d)
  if 'corrected' in friction_mode:
   b=id(mj.mjtObj.mjOBJ_BODY,'base'); T=np.eye(4); T[:3,:3]=d.xmat[b].reshape(3,3); T[:3,3]=d.xpos[b]; D=T@np.linalg.inv(np.asarray(snap['base_matrix'])); R=np.ascontiguousarray(D[:3,:3]); dq=np.zeros(4); mj.mju_mat2Quat(dq,R.ravel())
   for n in snap['objects']:
    a=m.jnt_qposadr[id(mj.mjtObj.mjOBJ_JOINT,n+'_free')]; d.qpos[a:a+3]=R@d.qpos[a:a+3]+D[:3,3]; q=np.zeros(4); mj.mju_mulQuat(q,dq,d.qpos[a+3:a+7].copy()); d.qpos[a+3:a+7]=q/np.linalg.norm(q)
  mj.mj_forward(m,d)
  initial_cube=d.xpos[cube].copy()
  audit=[]
  for g in range(m.ngeom):
   b=int(m.geom_bodyid[g]); name=mj.mj_id2name(m,mj.mjtObj.mjOBJ_BODY,b)
   if b in fingers or b==cube or (m.geom_contype[g] and b==0):
    audit.append(dict(geom=g,name=mj.mj_id2name(m,mj.mjtObj.mjOBJ_GEOM,g),body=name,friction=m.geom_friction[g].tolist(),condim=int(m.geom_condim[g]),solref=m.geom_solref[g].tolist(),solimp=m.geom_solimp[g].tolist(),margin=float(m.geom_margin[g]),gap=float(m.geom_gap[g]),contype=int(m.geom_contype[g]),conaffinity=int(m.geom_conaffinity[g]),type=int(m.geom_type[g]),size=m.geom_size[g].tolist()))
  (out/(label+'_geom.json')).write_text(json.dumps(audit,indent=2))
  trace=open(out/(label+'_contacts.csv'),'w',newline='')
  writer=csv.writer(trace);writer.writerow(['time','phase','geom1','geom2','other_body','distance_m','dim','normal_N','tangent1_N','tangent2_N','mu1','mu2','normal_x','normal_y','normal_z','contact_x','contact_y','contact_z','tangent_speed_m_s'])
  prev=np.asarray(snap['command']);rows=[];paired=[]; contacts={};maxforce=0.;bilateral=0; bilateral_hold=0; effective_mu=[]; inactive=0; active=0; min_dist=0.; max_inactive_force=0.; active_by_phase={}
  for k in range(k0,len(commands)):
   cmd=commands[k]
   for j in range(10):
    d.ctrl[acts]=cmd if mode=='hold' else prev+(cmd-prev)*(j+1)/10
    mj.mj_step(m,d); assert np.isfinite(d.qpos).all() and np.isfinite(d.qvel).all();assert abs(d.time-((k-k0)*10+j+1)/600)<1e-5
    seen=set()
    for ci in range(d.ncon):
     co=d.contact[ci];b1,b2=[int(m.geom_bodyid[g]) for g in (co.geom1,co.geom2)]
     if cube not in (b1,b2): continue
     other=b2 if b1==cube else b1; name=mj.mj_id2name(m,mj.mjtObj.mjOBJ_BODY,other) or str(other);contacts[name]=contacts.get(name,0)+1
     if phases[k] in ('close','close_hold','lift','lift_hold','final_hold'):
      f=np.zeros(6);mj.mj_contactForce(m,d,ci,f)
      jp1=np.zeros((3,m.nv));jp2=np.zeros((3,m.nv))
      mj.mj_jac(m,d,jp1,None,co.pos,b1);mj.mj_jac(m,d,jp2,None,co.pos,b2)
      rel=(jp2-jp1)@d.qvel
      frame=np.asarray(co.frame).reshape(3,3)
      writer.writerow([d.time+k0/60,phases[k],int(co.geom1),int(co.geom2),name,float(co.dist),int(co.dim),*f[:3],*co.friction[:2],*frame[0],*co.pos,float(np.linalg.norm((frame@rel)[1:]))])
     if other in fingers:
      f=np.zeros(6);mj.mj_contactForce(m,d,ci,f);maxforce=max(maxforce,float(abs(f[0])))
      if co.efc_address<0:
       inactive+=1; max_inactive_force=max(max_inactive_force,float(np.linalg.norm(f)))
      else:
       active+=1; min_dist=min(min_dist,float(co.dist)); active_by_phase[str(phases[k])]=active_by_phase.get(str(phases[k]),0)+1
      if co.efc_address>=0 and f[0]>1e-6:
       seen.add(other); effective_mu.append(float(co.friction[0]))
    bilateral+=len(seen)==2;bilateral_hold+=int(len(seen)==2 and phases[k]=='final_hold')
    rows.append(np.r_[d.time,d.qpos[qa],d.qvel[va],d.actuator_force[acts],len(seen)])
   mj.mj_forward(m,d); paired.append(d.xpos[cube].copy());prev=cmd.copy()
  trace.close()
  a=np.asarray(rows);p=np.asarray(paired);e=a[9::10,1:9]-ref[k0:];warn=sum(int(w.number) for w in d.warning);lim=m.jnt_range[js[6:]];q=a[:,7:9];viol=np.maximum(np.maximum(lim[:,0]-q,q-lim[:,1]),0)
  np.savez_compressed(out/(label+'.npz'),raw=a,cube_xyz=p,isaac_cube_xyz=refcube[k0:],phase=phases[k0:])
  results.append(dict(restart_index=k0,initial_cube_xyz=initial_cube.tolist(),rise_from_restart_m=float(p[-1,2]-initial_cube[2]),inactive_finger_contacts=inactive,active_finger_contacts=active,min_active_distance_m=min_dist,max_inactive_force_N=max_inactive_force,active_by_phase=active_by_phase,mode=mode,friction_mode=friction_mode,effective_finger_cube_mu_range=[min(effective_mu),max(effective_mu)] if effective_mu else None,warnings=warn,arm_rmse_deg=np.rad2deg(np.sqrt(np.mean(e[:,:6]**2,axis=0))).tolist(),finger_paired_max_mm=float(1000*np.max(abs(e[:,6:]))),finger_limit_mm=float(1000*np.max(viol)),finger_max_speed_m_s=float(np.max(abs(a[:,15:17]))),cube_lift_final_m=float(p[-1,2]-start[2]),cube_lift_min_final_hold_m=float(np.min(p[hold[k0:],2])-start[2]),cube_xyz_rmse_mm=float(1000*np.sqrt(np.mean(np.sum((p-refcube[k0:])**2,axis=1)))),cube_contact_counts=contacts,bilateral_physics_steps=int(bilateral),bilateral_final_hold_steps=int(bilateral_hold),max_finger_cube_normal_force_N=maxforce,threshold_lift_pass=bool(np.min(p[hold[k0:],2])-start[2]>=r['lift_threshold_m'] and warn==0)))
(out/'comparison.json').write_text(json.dumps(dict(isaac_lift_final_m=float(refcube[-1,2]-start[2]),isaac_lift_min_final_hold_m=float(np.min(refcube[hold,2])-start[2]),lift_threshold_m=r['lift_threshold_m'],isaac_lift_pass=bool(np.min(refcube[hold,2])-start[2]>=r['lift_threshold_m']),results=results,note='Diagnostic restarts before close or lift. Reference joint positions and velocities restored; object velocities and solver warmstart/contact history not restored. Corrected object pose only at restart; table unchanged. No Isaac contact force captured. Contact counts are geom contacts, not unique steps. Finger/cube friction 0.5 throughout. gap is detection buffer in MuJoCo 3.15; margin zero. Solref time constants are sensitivity candidates, not measured PhysX equivalents. Table parameters unchanged; cube and finger gap may affect other pairs; initial cube velocities assumed zero. Linear changes substep targets; hold uses exact Isaac commands.'),indent=2,allow_nan=False))
