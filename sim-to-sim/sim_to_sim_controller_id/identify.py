import os,json,itertools,traceback,hashlib
from pathlib import Path
import numpy as np
import mujoco as mj
root=Path(os.environ['ROOT']); out=Path(os.environ['OUT']); model=Path(os.environ['CANDIDATE'])
paths={'free':'gripper_rate_20261204_113316_11412/isaac_response.json','red':'base_audit_20261204_124845_14153/isaac_grasp.json','yellow':'rgb_validation_20261204_135034_18478/yellow/reference/isaac_grasp.json','blue':'rgb_next_20261204_140319_20480/blue_lift/reference/isaac_grasp.json'}
refs={k:json.loads((root/v).read_text()) for k,v in paths.items()}; targets={'red':'Cube_7cm','yellow':'YellowCube','blue':'BlueCube'}
for r in refs.values():
 assert len(r['physics_ticks'])==len(r['samples']) and np.allclose(r['physics_ticks'],1/60,atol=1e-6,rtol=0)
 assert np.allclose([s['time'] for s in r['samples']],np.arange(1,len(r['samples'])+1)/60,atol=.002,rtol=0)
basegain=(1718873.375,57295.78125,30000.,1000.)
m=mj.MjModel.from_xml_path(str(model)); m.opt.timestep=1/600; m.opt.integrator=mj.mjtIntegrator.mjINT_IMPLICITFAST
B=mj.mjtObj.mjOBJ_BODY; J=mj.mjtObj.mjOBJ_JOINT; A=mj.mjtObj.mjOBJ_ACTUATOR; S=mj.mjtObj.mjOBJ_SITE
def ident(kind,n):
 i=mj.mj_name2id(m,kind,n); assert i>=0,n; return i
names=refs['free']['names']; js=[ident(J,n) for n in names]; qa=m.jnt_qposadr[js]; va=m.jnt_dofadr[js]; acts=[ident(A,n+'_position') for n in names]; base=ident(B,'base'); tool=ident(S,'tool0'); key=ident(mj.mjtObj.mjOBJ_KEY,'home'); fingers={ident(B,n) for n in ('tool1_1','tool1_2')}; cubes={ident(B,n) for n in targets.values()}; origbase=(m.body_pos[base].copy(),m.body_quat[base].copy()); assert m.body_jntnum[base]==0 and m.body_parentid[base]==0
for g in range(m.ngeom):
 if int(m.geom_bodyid[g]) in fingers|cubes and (m.geom_contype[g] or m.geom_conaffinity[g]): m.geom_friction[g,0]=.5
results=[]
def save():
 (out/'results.json').write_text(json.dumps(results,indent=2,allow_nan=False))
def run(task,scale,mode,trace=False):
 r=refs[task]; ss=r['samples']; assert r['names']==names
 d=mj.MjData(m); rd=mj.MjData(m); mj.mj_resetDataKeyframe(m,d,key); m.body_pos[base],m.body_quat[base]=origbase
 if task!='free':
  T=np.asarray(ss[0]['base_matrix']); R=T[:3,:3].copy();R/=np.linalg.norm(R,axis=0);q=np.zeros(4);mj.mju_mat2Quat(q,np.ascontiguousarray(R).ravel());m.body_pos[base]=T[:3,3];m.body_quat[base]=q
  for n,(p,q) in r['initial_objects'].items():
   a=m.jnt_qposadr[ident(J,n+'_free')];d.qpos[a:a+7]=np.r_[p,np.asarray(q)/np.linalg.norm(q)]
 d.qpos[qa]=r['initial'];d.qvel[:]=0;d.qvel[va]=r['initial_velocity'];d.ctrl[acts]=r['initial']; gains=np.asarray(basegain)*scale
 for i,a in enumerate(acts):
  p,v=gains[:2] if i<6 else gains[2:];m.actuator_gainprm[a,0]=p;m.actuator_biasprm[a,1]=-p;m.actuator_biasprm[a,2]=-v
 mj.mj_forward(m,d); prev=np.asarray(r['initial']); rows=[]; peak=0.; speed=0.; limit=0.; bilateral=0; cube=ident(B,targets[task]) if task!='free' else -1; lim=m.jnt_range[js[6:]]; maxforce=np.zeros(8); contact_count=0
 for k,s in enumerate(ss):
  cmd=np.asarray(s['command']); seen=set()
  for j in range(10):
   d.ctrl[acts]=cmd if mode=='hold' else prev+(cmd-prev)*(j+1)/10
   mj.mj_step(m,d)
   if not np.isfinite(d.qpos).all() or not np.isfinite(d.qvel).all(): raise RuntimeError('nonfinite state')
   speed=max(speed,float(np.max(abs(d.qvel[va[6:]])))); fpos=d.qpos[qa[6:]];limit=max(limit,float(np.max(np.maximum(np.maximum(lim[:,0]-fpos,fpos-lim[:,1]),0))))
   maxforce=np.maximum(maxforce,abs(d.actuator_force[acts])); seen=set()
   if cube>=0:
    for ci in range(d.ncon):
     co=d.contact[ci]; pair={int(m.geom_bodyid[co.geom1]),int(m.geom_bodyid[co.geom2])}
     if cube in pair and pair&fingers:
      f=np.zeros(6);mj.mj_contactForce(m,d,ci,f)
      if f[0]>1e-6: seen|=pair&fingers;peak=max(peak,float(f[0]));contact_count+=1
    bilateral+=int(len(seen)==2)
  prev=cmd; mj.mj_forward(m,d); rd.qpos[:]=d.qpos; rd.qpos[qa]=s['qpos']; mj.mj_forward(m,rd)
  rows.append(np.r_[d.qpos[qa],d.qvel[va],d.site_xpos[tool]-rd.site_xpos[tool],d.xpos[cube] if cube>=0 else np.zeros(3),int(len(seen)==2)])
 a=np.asarray(rows); qr=np.asarray([s['qpos'] for s in ss]); vr=np.asarray([s['qvel'] for s in ss]); e=a[:,:8]-qr; ev=a[:,8:16]-vr
 z=dict(task=task,scale=list(scale),gains=gains.tolist(),mode=mode,arm_rmse_deg=np.rad2deg(np.sqrt(np.mean(e[:,:6]**2,axis=0))).tolist(),arm_velocity_rmse_rad_s=np.sqrt(np.mean(ev[:,:6]**2,axis=0)).tolist(),finger_rmse_mm=(1000*np.sqrt(np.mean(e[:,6:]**2,axis=0))).tolist(),finger_max_mm=float(1000*np.max(abs(e[:,6:]))),finger_velocity_rmse_m_s=np.sqrt(np.mean(ev[:,6:]**2,axis=0)).tolist(),ee_rmse_fixed_base_mm=float(1000*np.sqrt(np.mean(np.sum(a[:,16:19]**2,axis=1)))),finger_speed_m_s=speed,finger_limit_mm=1000*limit,warnings=sum(int(w.number) for w in d.warning),peak_actuator_force=maxforce.tolist(),peak_normal_N=peak,bilateral_substeps=bilateral,contact_count=contact_count)
 z['stable']=z['warnings']==0 and speed<=.21 and limit<=.0001
 z['score']=max(z['arm_rmse_deg'])/.1+z['finger_max_mm']/.5+max(z['arm_velocity_rmse_rad_s'])/.1+max(z['finger_velocity_rmse_m_s'])/.02
 if cube>=0:
  p=a[:,19:22];pr=np.asarray([s['objects'][targets[task]][0] for s in ss]); start=np.asarray(r['initial_objects'][targets[task]][0]); h=1000*(p[:,2]-start[2]); hr=1000*(pr[:,2]-start[2]); n=min(60,len(h)); threshold=.9*float(hr[-1]); z.update(reference_final_mm=float(hr[-1]),final_mm=float(h[-1]),min_last_second_mm=float(min(h[-n:])),reference_min_last_second_mm=float(min(hr[-n:])),cube_rmse_mm=float(1000*np.sqrt(np.mean(np.sum((p-pr)**2,axis=1)))),last_second_bilateral_fraction=float(a[-n:,22].mean()),lift_gate_mm=threshold)
  z['task_pass']=bool(threshold>0 and min(h[-n:])>=threshold and z['last_second_bilateral_fraction']>=.9 and z['stable'])
 if trace: np.savez_compressed(out/(task+'_'+mode+'_'+'_'.join(map(str,scale))+'.npz'),time=[s['time'] for s in ss],command=[s['command'] for s in ss],reference_qpos=qr,reference_qvel=vr,actual=a)
 return z
def safe(task,scale,mode,trace=False):
 try: z=run(task,scale,mode,trace)
 except Exception as e: z=dict(task=task,scale=list(scale),mode=mode,error=repr(e));traceback.print_exc()
 results.append(z);save();print(json.dumps(z),flush=True);return z
# Exact 60Hz command hold is primary. Linear is a separately labeled interpolation control.
base_scale=(1.,1.,1.,1.)
for mode in ('hold','linear'):
 safe('free',base_scale,mode,True)
# Coordinate search of arm/finger gains, ranked by free-space response, not image or grasp fitting.
for i in range(4):
 for val in (.25,.5,2.):
  x=list(base_scale);x[i]=val;safe('free',tuple(x),'hold')
free=[z for z in results if z['task']=='free' and z['mode']=='hold' and 'score' in z and z['stable']]
if free:
 arm=min(free,key=lambda z:max(z['arm_rmse_deg'])/.1+max(z['arm_velocity_rmse_rad_s'])/.1)
 grip=min(free,key=lambda z:z['finger_max_mm']/.5+max(z['finger_velocity_rmse_m_s'])/.02)
 combo=tuple(arm['scale'][:2]+grip['scale'][2:]);safe('free',combo,'hold',True)
free=sorted([z for z in results if z['task']=='free' and z['mode']=='hold' and 'score' in z and z['stable']],key=lambda z:z['score'])
scales=list(dict.fromkeys([base_scale]+[tuple(z['scale']) for z in free[:3]]))
for scale in scales: safe('red',scale,'hold',True)
safe('red',base_scale,'linear',True)
# Red is calibration; yellow and blue are held out. Do not declare success from free response alone.
red=[z for z in results if z['task']=='red' and z['mode']=='hold' and 'score' in z]
if red:
 best=min(red,key=lambda z:(not z['task_pass'],not z['stable'],z['cube_rmse_mm'],z['score'])); chosen=tuple(best['scale'])
 for task in ('yellow','blue'): safe(task,chosen,'hold',True)
 (out/'selection.json').write_text(json.dumps({'selected_scale':chosen,'red_pass':best['task_pass'],'all_three_pass':all(any(z['task']==t and z['mode']=='hold' and tuple(z['scale'])==chosen and z.get('task_pass') for z in results) for t in targets),'note':'Diagnostic candidate only. One run per task; no repeatability qualification.'},indent=2))
(out/'provenance.json').write_text(json.dumps({'model':str(model),'model_sha256':hashlib.sha256(model.read_bytes()).hexdigest(),'references':{k:{'path':v,'sha256':hashlib.sha256((root/v).read_bytes()).hexdigest()} for k,v in paths.items()},'mujoco_version':mj.__version__,'physics_hz':600,'command_hz':60,'note':'No VLA; no qpos forcing after initialization; no RGB changes. Fixed base first recorded pose, object initial velocities zero, friction .5 on fingers/cubes only; EE metric isolates joint tracking using same fixed base. No actuator force limits added. Candidate gain range heuristic.'},indent=2))
