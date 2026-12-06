import os,json
from pathlib import Path
import numpy as np
import mujoco as mj
from PIL import Image
out=Path(os.environ['RESPONSE_DIR']); out.mkdir(parents=True,exist_ok=True)
r=json.loads(Path(os.environ['REFERENCE']).read_text()); ss=r['samples']; names=r['names']; target=os.environ['TARGET']; path=os.environ['CANDIDATE']; mode=os.environ['MODE']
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
mj.mj_resetDataKeyframe(m,d,id(mj.mjtObj.mjOBJ_KEY,'home'));state(d,r['initial'],r['initial_objects']);d.qvel[:]=0;d.qvel[va]=r['initial_velocity'];d.ctrl[acts]=r['initial'];setbase(m,ss[0]['base_matrix'])
for i,a in enumerate(acts):
 p,v=(1718873.375,57295.78125) if i<6 else (30000.,1000.);m.actuator_gainprm[a,0]=p;m.actuator_biasprm[a,1]=-p;m.actuator_biasprm[a,2]=-v
fingers={id(B,n) for n in ['tool1_1','tool1_2']}; bodies=fingers|{id(B,n) for n in obj}
for g in range(m.ngeom):
 if int(m.geom_bodyid[g]) in bodies and (m.geom_contype[g] or m.geom_conaffinity[g]): m.geom_friction[g,0]=.5
mj.mj_forward(m,d); start=np.asarray(r['initial_objects'][target][0]);prev=np.asarray(r['initial']);rows=[]; frames=[]; bilateral=0; peak=0.; (out/'images').mkdir(exist_ok=True)
# Separate render contexts, fixed shared visual model; reference state is recorded, not independently simulated here.
with mj.Renderer(m,height=720,width=1280) as dr, mj.Renderer(ref,height=720,width=1280) as rr:
 for k,s in enumerate(ss):
  cmd=np.asarray(s['command']);seen=set()
  for j in range(10):
   d.ctrl[acts]=cmd if mode=='hold' else prev+(cmd-prev)*(j+1)/10
   mj.mj_step(m,d);assert np.isfinite(d.qpos).all() and np.isfinite(d.qvel).all()
   seen=set()
   for c in range(d.ncon):
    co=d.contact[c]; pair={int(m.geom_bodyid[co.geom1]),int(m.geom_bodyid[co.geom2])}
    if cube in pair and pair & fingers:
     seen |= pair & fingers;f=np.zeros(6);mj.mj_contactForce(m,d,c,f);peak=max(peak,abs(float(f[0])))
   bilateral+=int(len(seen)==2)
  prev=cmd; mj.mj_forward(m,d);state(rd,s['qpos'],s['objects']);setbase(ref,s['base_matrix']);mj.mj_forward(ref,rd)
  rows.append(dict(time=s['time'],phase=s['phase'],qpos=d.qpos[qa].tolist(),reference_qpos=s['qpos'],cube_xyz=d.xpos[cube].tolist(),reference_cube_xyz=s['objects'][target][0],ee_xyz=d.site_xpos[tool].tolist(),reference_ee_xyz=rd.site_xpos[tool].tolist(),bilateral_last_substep=len(seen)==2))
  if (k+1)%60==0 or k==len(ss)-1 or ss[k+1]['phase']!=s['phase']:
   for cam in ['left_Camera','right_Camera']:
    rr.update_scene(rd,camera=cam);a=rr.render().copy();dr.update_scene(d,camera=cam);b=dr.render().copy();stem=f'{k+1:05d}_{cam}'
    Image.fromarray(a).save(out/'images'/(stem+'_reference.png'));Image.fromarray(b).save(out/'images'/(stem+'_dynamic.png'))
    frames.append(dict(index=k,time=s['time'],phase=s['phase'],camera=cam,mae=float(np.abs(a.astype(float)-b.astype(float)).mean()/255),exact_pixel_fraction=float(np.mean(np.all(a==b,axis=2)))))
  if (k+1)%600==0: print(k+1,len(ss),flush=True)
q=np.array([x['qpos'] for x in rows]); qr=np.array([x['reference_qpos'] for x in rows]); p=np.array([x['cube_xyz'] for x in rows]);pr=np.array([x['reference_cube_xyz'] for x in rows]);ee=np.array([x['ee_xyz'] for x in rows]);er=np.array([x['reference_ee_xyz'] for x in rows]);hold=np.array([x['phase']=='final_hold' for x in rows]);assert hold.any();warn=sum(int(w.number) for w in d.warning)
result=dict(target=target,mode=mode,samples=len(rows),warnings=warn,arm_rmse_deg=np.rad2deg(np.sqrt(np.mean((q[:,:6]-qr[:,:6])**2,axis=0))).tolist(),finger_max_difference_mm=float(1000*np.max(abs(q[:,6:]-qr[:,6:]))),ee_rmse_mm=float(1000*np.sqrt(np.mean(np.sum((ee-er)**2,axis=1)))),cube_rmse_mm=float(1000*np.sqrt(np.mean(np.sum((p-pr)**2,axis=1)))),reference_lift_final_mm=float(1000*(pr[-1,2]-start[2])),dynamic_lift_final_mm=float(1000*(p[-1,2]-start[2])),dynamic_min_hold_lift_mm=float(1000*(p[hold,2].min()-start[2])),bilateral_substeps=bilateral,peak_normal_N=peak,common_rgb_mae=float(np.mean([x['mae'] for x in frames])),frames=frames,note='Fixed dynamic base uses first recorded base (initial proxy); reference uses per-step recorded base. Initial object velocities assumed zero. EE reference reconstructed from recorded joints in shared model. Images at 1Hz and phase endpoints, not 5Hz training dataset.')
(out/'comparison.json').write_text(json.dumps(result,indent=2,allow_nan=False));(out/'trajectory.json').write_text(json.dumps(rows,allow_nan=False))
