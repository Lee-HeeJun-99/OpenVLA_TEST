import os, json, math
from pathlib import Path
import xml.etree.ElementTree as ET
import mujoco as mj
import numpy as np
out=Path(os.environ['DRIVE_DIR']); source=Path(os.environ['CANDIDATE'])
names=[f'joint_{i}' for i in range(1,7)]+['gripper_joint_1','gripper_joint_2']
# Authored USD force-drive values; angular degree-based conversion is a candidate,
# not a verified runtime equivalence. No gravity compensation or state clamping.
variants={'baseline':(100,10,100,10),'usd_numeric':(30000,1000,30000,1000),'usd_angular_degree_conversion':(30000*180/math.pi,1000*180/math.pi,30000,1000)}
results=[]
for label,(ak,av,fk,fv) in variants.items():
 for hz in (60,120,500):
  record={'variant':label,'hz':hz,'arm_kp':ak,'arm_kv':av,'finger_kp':fk,'finger_kv':fv}
  try:
   m=mj.MjModel.from_xml_path(str(source)); m.opt.timestep=1/hz
   d=mj.MjData(m); key=mj.mj_name2id(m,mj.mjtObj.mjOBJ_KEY,'home'); assert key>=0
   mj.mj_resetDataKeyframe(m,d,key)
   js=[mj.mj_name2id(m,mj.mjtObj.mjOBJ_JOINT,n) for n in names]; assert min(js)>=0
   acts=[mj.mj_name2id(m,mj.mjtObj.mjOBJ_ACTUATOR,n+'_position') for n in names]; assert min(acts)>=0
   qa=m.jnt_qposadr[js]; va=m.jnt_dofadr[js]; target=d.qpos[qa].copy()
   assert np.allclose(d.ctrl[acts],target,atol=1e-10)
   for i,a in enumerate(acts):
    kp,kv=(ak,av) if i<6 else (fk,fv)
    m.actuator_gainprm[a,0]=kp; m.actuator_biasprm[a,1]=-kp; m.actuator_biasprm[a,2]=-kv
   mj.mj_forward(m,d)
   record['initial_bias_force']=d.qfrc_bias[va].tolist(); record['initial_passive_force']=d.qfrc_passive[va].tolist()
   record['force_limited']=m.actuator_forcelimited[acts].tolist(); record['force_range']=m.actuator_forcerange[acts].tolist()
   maxerr=np.zeros(8); peakforce=np.zeros(8); maxvel=np.zeros(8); samples=[]; failure=None
   for k in range(hz*5):
    mj.mj_step(m,d)
    if not np.all(np.isfinite(d.qpos)) or not np.all(np.isfinite(d.qvel)) or abs(d.time-(k+1)/hz)>1e-6:
     failure='nonfinite or time reset'; break
    err=np.abs(d.qpos[qa]-target); maxerr=np.maximum(maxerr,err); peakforce=np.maximum(peakforce,np.abs(d.actuator_force[acts])); maxvel=np.maximum(maxvel,np.abs(d.qvel[va]))
    if (k+1)%(hz//5)==0: samples.append({'time':float(d.time),'qpos':d.qpos[qa].tolist(),'error':err.tolist(),'force':d.actuator_force[acts].tolist(),'contacts':int(d.ncon)})
   warnings=[int(w.number) for w in d.warning]
   record.update(failure=failure,warnings=warnings,time=float(d.time),max_error=maxerr.tolist(),final_error=np.abs(d.qpos[qa]-target).tolist(),peak_force=peakforce.tolist(),max_velocity=maxvel.tolist(),samples=samples)
   record['hold_gate']=bool(not failure and not any(warnings) and d.time>=4.99999 and maxerr[:6].max()<=math.radians(.5) and maxerr[6:].max()<=.0005)
  except Exception as e: record.update(failure=repr(e),hold_gate=False)
  results.append(record); print(json.dumps({k:v for k,v in record.items() if k!='samples'},allow_nan=False),flush=True)
  (out/'drive.json').write_text(json.dumps({'status':'DIAGNOSTIC_ONLY','source':str(source),'joint_order':names,'results':results},indent=2,allow_nan=False))
