import json, os
from pathlib import Path
import mujoco as mj
import numpy as np
out=Path(os.environ['CHECK_DIR']); path=os.environ['CANDIDATE']
ref=json.loads(Path(__file__).with_name('isaac_probe.json').read_text())
T=np.asarray(ref['usd_world_matrices_column']['/World/a0509/base'])
def rotation(a):
    u,s,v=np.linalg.svd(a); r=u@v
    assert np.linalg.det(r)>0
    return r
m=mj.MjModel.from_xml_path(path); d=mj.MjData(m); mj.mj_resetDataKeyframe(m,d,0)
for n,q in zip(ref['joint_names'],ref['qpos']):
    j=mj.mj_name2id(m,mj.mjtObj.mjOBJ_JOINT,n); assert j>=0
    d.qpos[m.jnt_qposadr[j]]=q
base=mj.mj_name2id(m,mj.mjtObj.mjOBJ_BODY,'base'); m.body_pos[base]=T[:3,3]
quat=np.zeros(4); mj.mju_mat2Quat(quat,np.ascontiguousarray(rotation(T[:3,:3])).ravel()); m.body_quat[base]=quat
mj.mj_forward(m,d)
projection={}
for n in ('left_Camera','right_Camera'):
    i=mj.mj_name2id(m,mj.mjtObj.mjOBJ_CAMERA,n); assert i>=0
    mat=np.asarray(ref['usd_world_matrices_column']['/World/a0509/link_6/tool0/'+n]); R=rotation(mat[:3,:3]); p=mat[:3,3]
    f=1280*2.12/5.376; fm=360/np.tan(np.deg2rad(m.cam_fovy[i])/2)
    pts=np.array([[x*z,y*z,-z] for z in (.1,.3,1.,2.) for x in (-.5,0,.5) for y in (-.3,0,.3)])@R.T+p
    def project(pos,rot,focal):
        v=(pts-pos)@rot; assert np.all(v[:,2]<0)
        return np.stack((640-focal*v[:,0]/v[:,2],360+focal*v[:,1]/v[:,2]),axis=1)
    e=np.linalg.norm(project(p,R,f)-project(d.cam_xpos[i],d.cam_xmat[i].reshape(3,3),fm),axis=1)
    projection[n]={'nominal_usd_fx':f,'mujoco_fx':fm,'rmse_px':float(np.sqrt(np.mean(e**2))),'max_px':float(e.max()),'points':len(e)}
# Independent dynamic screening, use original base and home keyframe. No tuning.
dynamics={}
for hz in (60,120,500):
    m=mj.MjModel.from_xml_path(path); m.opt.timestep=1/hz; d=mj.MjData(m); mj.mj_resetDataKeyframe(m,d,0)
    adr=np.array([m.jnt_qposadr[mj.mj_name2id(m,mj.mjtObj.mjOBJ_JOINT,n)] for n in ref['joint_names']]); arm=adr[:6]; target=d.qpos[adr].copy(); start=d.qpos.copy(); samples=[]; failure=None
    for k in range(hz*5):
        mj.mj_step(m,d)
        if not np.all(np.isfinite(d.qpos)) or not np.all(np.isfinite(d.qvel)):
            failure='nonfinite'; break
        if abs(d.time-(k+1)/hz)>1e-6:
            failure='time discontinuity / possible automatic reset'; break
        if (k+1)%(hz//5)==0:
            samples.append({'time_s':float(d.time),'arm_max_abs_error_rad':float(np.max(np.abs(d.qpos[arm]-target[:6]))),'finger_max_abs_error_m':float(np.max(np.abs(d.qpos[adr[6:]]-target[6:]))),'qpos':d.qpos.tolist(),'ncon':int(d.ncon)})
    dynamics[str(hz)]={'failure':failure,'samples':samples,'warnings':[int(w.number) for w in d.warning],'time_s':float(d.time),'max_sampled_arm_error_rad':max((s['arm_max_abs_error_rad'] for s in samples),default=None),'max_sampled_finger_error_m':max((s['finger_max_abs_error_m'] for s in samples),default=None)}
result={'status':'DIAGNOSTIC_ONLY','projection_scope':'analytic nominal pinhole, one observed pose, not measured rendered correspondences','projection':projection,'dynamic_scope':'MuJoCo home hold only, no Isaac comparison, provisional gains','dynamics':dynamics}
(out/'check.json').write_text(json.dumps(result,indent=2,allow_nan=False)); print(json.dumps({'projection':projection,'dynamics':{k:{a:b for a,b in v.items() if a!='samples'} for k,v in dynamics.items()}},indent=2))
