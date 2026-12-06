import os,json
from pathlib import Path
import numpy as np
import mujoco as mj
out=Path(os.environ['RESPONSE_DIR']); r=json.loads((out/'isaac_response.json').read_text()); names=r['names']; targets=np.asarray(r['targets']); ref=np.asarray([s['qpos'] for s in r['samples']]); refv=np.asarray([s['qvel'] for s in r['samples']]); times=np.asarray([s['time'] for s in r['samples']]); expected=np.arange(1,len(times)+1)/60
assert len(times)==len(targets)*12 and len(r['physics_ticks'])==len(times) and np.allclose(r['physics_ticks'],1/60,atol=1e-6,rtol=0) and np.allclose(times,expected,atol=1e-4,rtol=0)
refcmd=np.asarray([s['command'] for s in r['samples']]); results=[]
for hz,mode in [(600,'linear'),(600,'hold_isaac_60hz')]:
 m=mj.MjModel.from_xml_path(os.environ['CANDIDATE']); m.opt.timestep=1/hz; m.opt.integrator=mj.mjtIntegrator.mjINT_IMPLICITFAST; d=mj.MjData(m)
 key=mj.mj_name2id(m,mj.mjtObj.mjOBJ_KEY,'home'); assert key>=0; mj.mj_resetDataKeyframe(m,d,key)
 js=[mj.mj_name2id(m,mj.mjtObj.mjOBJ_JOINT,n) for n in names]; acts=[mj.mj_name2id(m,mj.mjtObj.mjOBJ_ACTUATOR,n+'_position') for n in names]; assert min(js+acts)>=0
 qa=m.jnt_qposadr[js]; va=m.jnt_dofadr[js]; d.qpos[qa]=r['initial']; d.qvel[:]=0; d.qvel[va]=r['initial_velocity']; d.ctrl[acts]=r['initial']
 for i,a in enumerate(acts):
  p,v=(1718873.375,57295.78125) if i<6 else (30000.,1000.); m.actuator_gainprm[a,0]=p; m.actuator_biasprm[a,1]=-p; m.actuator_biasprm[a,2]=-v
 mj.mj_forward(m,d); prev=np.asarray(r['initial']); rows=[]; contacts={}; n=hz//5; ratio=hz//60
 for k,target in enumerate(targets):
  for j in range(n):
   cmd=prev+(target-prev)*(j+1)/n if mode=='linear' else refcmd[k*12+j//ratio]
   d.ctrl[acts]=cmd; mj.mj_step(m,d); assert np.isfinite(d.qpos).all() and np.isfinite(d.qvel).all(); assert abs(d.time-(k*n+j+1)/hz)<1e-5
   for ci in range(d.ncon):
    co=d.contact[ci]; pair=tuple(sorted(int(m.geom_bodyid[g]) for g in (co.geom1,co.geom2)))
    names_pair=' | '.join(mj.mj_id2name(m,mj.mjtObj.mjOBJ_BODY,b) or str(b) for b in pair)
    contacts[names_pair]=contacts.get(names_pair,0)+1
   rows.append(np.concatenate(([d.time],d.qpos[qa],d.qvel[va],cmd,d.actuator_force[acts])))
  prev=target.copy()
 a=np.asarray(rows); q=a[:,1:9]; v=a[:,9:17]; cmd=a[:,17:25]; ix=np.arange(ratio-1,len(a),ratio); assert np.allclose(cmd[ix],refcmd,atol=1e-8,rtol=0)
 e=q[ix]-ref; lim=m.jnt_range[js[6:]]; viol=np.maximum(np.maximum(lim[:,0]-q[:,6:],q[:,6:]-lim[:,1]),0); warn=sum(int(w.number) for w in d.warning)
 row=dict(hz=hz,mode=mode,arm_rmse_deg=np.rad2deg(np.sqrt(np.mean(e[:,:6]**2,axis=0))).tolist(),finger_paired_rmse_mm=(1000*np.sqrt(np.mean(e[:,6:]**2,axis=0))).tolist(),finger_paired_max_mm=float(1000*np.max(abs(e[:,6:]))),finger_tracking_mm=float(1000*np.max(abs(q[:,6:]-cmd[:,6:]))),finger_speed=float(np.max(abs(v[:,6:]))),finger_limit_mm=float(1000*np.max(viol)),peak_arm_force_Nm=float(np.max(abs(a[:,25:31]))),warnings=warn)
 row['paired_max_pass']=row['finger_paired_max_mm']<=.5
 row['screen_pass']=max(row['arm_rmse_deg'])<=.1 and row['finger_tracking_mm']<=.5 and row['finger_limit_mm']<=.1+1e-9 and row['finger_speed']<=.21 and warn==0
 row['contact_step_counts']=contacts
 row['segments']={}
 for label in sorted(set(r['labels'])):
  mask=np.repeat(np.array(r['labels'])==label,12); sub=e[mask]
  fullmask=np.repeat(mask,ratio)
  row['segments'][label]={'finger_tracking_mm':float(1000*np.max(abs(q[fullmask,6:]-cmd[fullmask,6:]))),'isaac_tracking_mm':float(1000*np.max(abs(ref[mask,6:]-refcmd[mask,6:]))),'arm_rmse_deg':np.rad2deg(np.sqrt(np.mean(sub[:,:6]**2,axis=0))).tolist(),'finger_paired_max_mm':float(1000*np.max(abs(sub[:,6:])))}
 results.append(row); np.savez_compressed(out/f'{mode}_{hz}.npz',time=a[:,0],qpos=q,qvel=v,target=cmd,actuator_force=a[:,25:33]); print(row,flush=True)
(out/'comparison.json').write_text(json.dumps(dict(results=results,isaac_finger_tracking_mm=float(1000*np.max(abs(ref[:,6:]-refcmd[:,6:]))),isaac_finger_speed=float(np.max(abs(refv[:,6:]))),note='Linear modes sample the same ramp at different internal rates. hold_isaac_60hz repeats exact Isaac commands within each 60Hz interval. Diagnostic only, no contact or VLA validation.'),indent=2,allow_nan=False))

# Static base-relative FK at measured Isaac configurations; no stepping.
fk=[]
for snap in r['snapshots']:
 d.qpos[qa]=snap['qpos']; d.qvel[:]=0; mj.mj_forward(m,d)
 def matrix(name):
  kind=mj.mjtObj.mjOBJ_SITE if name=='tool0' else mj.mjtObj.mjOBJ_CAMERA if name.endswith('_Camera') else mj.mjtObj.mjOBJ_BODY
  i=mj.mj_name2id(m,kind,name); assert i>=0,name
  p,R=(d.site_xpos[i],d.site_xmat[i]) if name=='tool0' else (d.cam_xpos[i],d.cam_xmat[i]) if name.endswith('_Camera') else (d.xpos[i],d.xmat[i])
  T=np.eye(4); T[:3,:3]=R.reshape(3,3); T[:3,3]=p; return T
 def rigid(T):
  T=np.asarray(T,dtype=float).copy(); u,_,v=np.linalg.svd(T[:3,:3]); T[:3,:3]=u@v; assert np.linalg.det(T[:3,:3])>0; return T
 refbase=rigid(snap['matrices']['base']); mb=matrix('base'); metrics={}
 for name,T in snap['matrices'].items():
  A=np.linalg.inv(refbase)@rigid(T); B=np.linalg.inv(mb)@matrix(name)
  metrics[name]={'position_mm':float(1000*np.linalg.norm(A[:3,3]-B[:3,3])),'rotation_deg':float(np.rad2deg(np.arccos(np.clip((np.trace(A[:3,:3].T@B[:3,:3])-1)/2,-1,1))))}
 fk.append({'label':snap['label'],'step':snap['step'],'metrics':metrics})
(out/'fk.json').write_text(json.dumps(fk,indent=2,allow_nan=False))
