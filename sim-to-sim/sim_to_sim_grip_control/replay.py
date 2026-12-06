import os,json
from pathlib import Path
import numpy as np
import mujoco as mj
out=Path(os.environ['RESPONSE_DIR']); out.mkdir(parents=True,exist_ok=True)
r=json.loads(Path(os.environ['REFERENCE']).read_text()); ss=r['samples']; names=r['names']; target=os.environ['TARGET']; path=os.environ['CANDIDATE']; mode=os.environ['MODE']; force=float(os.environ.get('GRIP_FORCE_N','0')); assert 0<=force<=80
assert np.allclose(r['physics_ticks'],1/60,atol=1e-6,rtol=0) and len(r['physics_ticks'])==len(ss)
assert np.allclose([s['time'] for s in ss],np.arange(1,len(ss)+1)/60,atol=.002,rtol=0)
m=mj.MjModel.from_xml_path(path); ref=mj.MjModel.from_xml_path(path); d=mj.MjData(m); rd=mj.MjData(ref)
def id(kind,n):
 i=mj.mj_name2id(m,kind,n); assert i>=0,n; return i
B=mj.mjtObj.mjOBJ_BODY; J=mj.mjtObj.mjOBJ_JOINT; A=mj.mjtObj.mjOBJ_ACTUATOR; S=mj.mjtObj.mjOBJ_SITE
base=id(B,'base'); cube=id(B,target); tool=id(S,'tool0'); js=[id(J,n) for n in names]; qa=m.jnt_qposadr[js]; va=m.jnt_dofadr[js]; acts=[id(A,n+'_position') for n in names]; obj={n:m.jnt_qposadr[id(J,n+'_free')] for n in r['initial_objects']}
assert m.body_parentid[base]==0 and m.body_jntnum[base]==0

def setbase(model,T):
 T=np.asarray(T); R=T[:3,:3].copy();R/=np.linalg.norm(R,axis=0); assert np.allclose(R.T@R,np.eye(3),atol=1e-5) and np.linalg.det(R)>0
 q=np.zeros(4);mj.mju_mat2Quat(q,np.ascontiguousarray(R).ravel());model.body_pos[base]=T[:3,3];model.body_quat[base]=q

def state(data,q,objects):
 data.qpos[qa]=q
 for n,(p,q) in objects.items():
  a=obj[n];data.qpos[a:a+7]=np.r_[p,np.asarray(q)/np.linalg.norm(q)]

m.opt.timestep=1/600;m.opt.integrator=mj.mjtIntegrator.mjINT_IMPLICITFAST
mj.mj_resetDataKeyframe(m,d,id(mj.mjtObj.mjOBJ_KEY,'home'));state(d,r['initial'],r['initial_objects']);d.qvel[:]=0;d.qvel[va]=r['initial_velocity'];d.ctrl[acts]=r['initial'];setbase(m,r.get('initial_base_matrix',ss[0]['base_matrix']))
for i,a in enumerate(acts):
 p,v=(1718873.375,57295.78125) if i<6 else (30000.,1000.);m.actuator_gainprm[a,0]=p;m.actuator_biasprm[a,1]=-p;m.actuator_biasprm[a,2]=-v
# Preserve actuator configuration for ordinary position commands.
fa=np.asarray(acts[6:]); fqa=qa[6:]; fva=va[6:]; limits=m.jnt_range[js[6:]].copy()
assert np.allclose(limits,[[-.029,0],[0,.029]],atol=1e-5),limits
assert np.all(m.actuator_gaintype[fa]==mj.mjtGain.mjGAIN_FIXED)
assert np.all(m.actuator_biastype[fa]==mj.mjtBias.mjBIAS_AFFINE)
assert np.all(m.actuator_dyntype[fa]==mj.mjtDyn.mjDYN_NONE)
assert np.allclose(m.actuator_gear[fa,0],1),m.actuator_gear[fa]
original_gain=m.actuator_gainprm[fa].copy(); original_bias=m.actuator_biasprm[fa].copy(); original_limited=m.actuator_forcelimited[fa].copy(); original_range=m.actuator_forcerange[fa].copy()
if force>0:
 for i in range(2):
  if original_limited[i]: assert original_range[i,0]<=-force and original_range[i,1]>=force, 'Existing force limits prohibit candidate'
armed=False; force_steps=0; peak_speed=0.; peak_limit=0.; peak_act=np.zeros(8); hold_substeps=0; hold_bilateral=0
fingers={id(B,n) for n in ['tool1_1','tool1_2']}; bodies=fingers|{id(B,n) for n in obj}
for g in range(m.ngeom):
 if int(m.geom_bodyid[g]) in bodies and (m.geom_contype[g] or m.geom_conaffinity[g]): m.geom_friction[g,0]=.5
mj.mj_forward(m,d); start=np.asarray(r['initial_objects'][target][0]);prev=np.asarray(r['initial']);rows=[]; frames=[]; contact_trace=[]; attribution=[]; bilateral=0; peak=0.
# Separate render contexts, fixed shared visual model; reference state is recorded, not independently simulated here.
lift_idx=next(i for i,s in enumerate(ss) if s['phase']=='lift')
for k,s in enumerate(ss):
 cmd=np.asarray(s['command']);seen=set()
 for j in range(10):
  d.ctrl[acts]=cmd if mode=='hold' else prev+(cmd-prev)*(j+1)/10
  # The external position command is unchanged. Switch internally only after an
  # opening command and a subsequent full-close command. No reference state or
  # task phase is used by the controller.
  grip_cmd=d.ctrl[fa].copy()
  if np.max(abs(grip_cmd))>.010: armed=True
  active=bool(force>0 and armed and np.max(abs(grip_cmd))<=1e-8)
  if active:
   # Signed closing force, implicit velocity damping, and a smooth taper in the
   # final 1 mm of travel. Existing joint limits remain enforced by the solver.
   distance=np.array([-d.qpos[fqa[0]],d.qpos[fqa[1]]]); taper=np.clip(distance/.001,0,1)
   m.actuator_gainprm[fa,0]=0.; m.actuator_biasprm[fa,0]=np.array([1.,-1.])*force*taper
   m.actuator_biasprm[fa,1]=0.; m.actuator_biasprm[fa,2]=-1000.
   m.actuator_forcelimited[fa]=1; m.actuator_forcerange[fa,0]=-force; m.actuator_forcerange[fa,1]=force
   force_steps+=1
  else:
   m.actuator_gainprm[fa]=original_gain; m.actuator_biasprm[fa]=original_bias
   m.actuator_forcelimited[fa]=original_limited; m.actuator_forcerange[fa]=original_range
  mj.mj_step(m,d);assert np.isfinite(d.qpos).all() and np.isfinite(d.qvel).all()
  seen=set()
  for c in range(d.ncon):
   co=d.contact[c]; pair={int(m.geom_bodyid[co.geom1]),int(m.geom_bodyid[co.geom2])}
   if cube in pair and pair & fingers:
    f=np.zeros(6);mj.mj_contactForce(m,d,c,f);peak=max(peak,abs(float(f[0])))
    if co.efc_address>=0 and f[0]>1e-6: seen |= pair & fingers
  bilateral+=int(len(seen)==2)
  if s['phase']=='final_hold': hold_substeps+=1; hold_bilateral+=int(len(seen)==2)
  peak_speed=max(peak_speed,float(np.max(abs(d.qvel[fva])))); pos=d.qpos[fqa]; peak_limit=max(peak_limit,float(np.max(np.maximum(np.maximum(limits[:,0]-pos,pos-limits[:,1]),0))))
  peak_act=np.maximum(peak_act,abs(d.actuator_force[acts]))
  if lift_idx-12 <= k < lift_idx+60:
   contacts=[]
   for c in range(d.ncon):
    co=d.contact[c]; b1=int(m.geom_bodyid[co.geom1]); b2=int(m.geom_bodyid[co.geom2]); pair={b1,b2}
    if cube not in pair or not pair & fingers: continue
    f=np.zeros(6);mj.mj_contactForce(m,d,c,f)
    # Jacobian at the contact point, velocities in world coordinates.
    jac1=np.zeros((3,m.nv));jac2=np.zeros((3,m.nv));jp=np.zeros((3,m.nv))
    mj.mj_jac(m,d,jac1,jp,co.pos,b1);mj.mj_jac(m,d,jac2,jp,co.pos,b2)
    vel=(jac2-jac1)@d.qvel; frame=np.asarray(co.frame).reshape(3,3)
    contacts.append(dict(bodies=[mj.mj_id2name(m,B,b1),mj.mj_id2name(m,B,b2)],position=co.pos.tolist(),distance_mm=float(co.dist*1000),force_contact=f.tolist(),normal_world=frame[0].tolist(),relative_velocity_contact=(frame@vel).tolist(),active=bool(co.efc_address>=0)))
   contact_trace.append(dict(index=k,substep=j,time=float(d.time),phase=s['phase'],force_mode=active,qpos=d.qpos[qa].tolist(),qvel=d.qvel[va].tolist(),ctrl=d.ctrl[acts].tolist(),cube_xyz=d.qpos[obj[target]:obj[target]+3].tolist(),contacts=contacts, actuator_force=d.actuator_force[acts].tolist(), generalized_actuator=d.qfrc_actuator[va].tolist(), generalized_constraint=d.qfrc_constraint[va].tolist(), generalized_bias=d.qfrc_bias[va].tolist()))
 prev=cmd; mj.mj_forward(m,d);state(rd,s['qpos'],s['objects']);setbase(ref,s['base_matrix']);mj.mj_forward(ref,rd)
 rows.append(dict(time=s['time'],phase=s['phase'],qpos=d.qpos[qa].tolist(),qvel=d.qvel[va].tolist(),reference_qvel=s['qvel'],reference_qpos=s['qpos'],cube_xyz=d.xpos[cube].tolist(),reference_cube_xyz=s['objects'][target][0],ee_xyz=d.site_xpos[tool].tolist(),reference_ee_xyz=rd.site_xpos[tool].tolist(),bilateral_last_substep=len(seen)==2, actuator_force=d.actuator_force[acts].tolist(), generalized_constraint=d.qfrc_constraint[va].tolist(), isaac_efforts=s.get("efforts")))
 if (k+1)%600==0: print(k+1,len(ss),flush=True)
q=np.array([x['qpos'] for x in rows]); qr=np.array([x['reference_qpos'] for x in rows]); p=np.array([x['cube_xyz'] for x in rows]);pr=np.array([x['reference_cube_xyz'] for x in rows]);ee=np.array([x['ee_xyz'] for x in rows]);er=np.array([x['reference_ee_xyz'] for x in rows]);hold=np.array([x['phase']=='final_hold' for x in rows]);assert hold.any();warn=sum(int(w.number) for w in d.warning)
result=dict(target=target,mode=mode,samples=len(rows),warnings=warn,arm_rmse_deg=np.rad2deg(np.sqrt(np.mean((q[:,:6]-qr[:,:6])**2,axis=0))).tolist(),finger_max_difference_mm=float(1000*np.max(abs(q[:,6:]-qr[:,6:]))),ee_rmse_mm=float(1000*np.sqrt(np.mean(np.sum((ee-er)**2,axis=1)))),cube_rmse_mm=float(1000*np.sqrt(np.mean(np.sum((p-pr)**2,axis=1)))),reference_lift_final_mm=float(1000*(pr[-1,2]-start[2])),dynamic_lift_final_mm=float(1000*(p[-1,2]-start[2])),dynamic_min_hold_lift_mm=float(1000*(p[hold,2].min()-start[2])),bilateral_substeps=bilateral,peak_normal_N=peak,note='Fixed dynamic base uses recorded initial base if available; reference uses per-step recorded base. Initial object velocities assumed zero. EE reference reconstructed from recorded joints in shared model. No rendering. Substep force/contact buffers correspond to the dynamics evaluation during mj_step; state is post-integration. Endpoint forces recomputed by mj_forward.')
result.update(grip_force_candidate_N=force,force_mode_substeps=force_steps,finger_peak_speed_m_s=peak_speed,finger_limit_violation_mm=1000*peak_limit,peak_actuator_force=peak_act.tolist(),final_hold_bilateral_fraction=hold_bilateral/max(1,hold_substeps),final_hold_seconds=hold_substeps/600)
result['task_pass']=bool(result['reference_lift_final_mm']>0 and result['dynamic_min_hold_lift_mm']>=.9*result['reference_lift_final_mm'] and result['final_hold_bilateral_fraction']>=.9 and result['final_hold_seconds']>=.99 and warn==0 and peak_speed<=.21 and peak_limit<=.0001 and max(result['arm_rmse_deg'])<=.1)
(out/'comparison.json').write_text(json.dumps(result,indent=2,allow_nan=False));(out/'trajectory.json').write_text(json.dumps(rows,allow_nan=False))

(out/'contact_trace.json').write_text(json.dumps(contact_trace,allow_nan=False))
