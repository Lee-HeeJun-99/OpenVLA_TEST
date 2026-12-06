import os,json,math
from pathlib import Path
import numpy as np
import mujoco as mj
out=Path(os.environ["RESPONSE_DIR"])
r=json.loads((out/"isaac_response.json").read_text())
times=np.array([s["time"] for s in r["samples"]])
expected=np.arange(1,len(times)+1)/60
ticks=np.asarray(r["physics_ticks"],dtype=float)
if len(times)!=len(r["targets"])*12 or len(ticks)!=len(times) or not np.allclose(ticks,1/60,rtol=0,atol=1e-6):
    raise RuntimeError("Invalid physics step count or dt")
if not np.all(np.diff(times)>0):
    raise RuntimeError("Isaac timeline not monotonic")
# Do not compare trajectories if application updates did not advance simulation at 60Hz.
if np.max(np.abs(times-expected))>1e-4:
    raise RuntimeError(f"Isaac timeline mismatch: max {np.max(np.abs(times-expected))} s")
ref=np.array([s["qpos"] for s in r["samples"]])
results=[]
for label,kp,kv in [("usd_numeric",30000,1000),("usd_angular_degree_conversion",30000*180/math.pi,1000*180/math.pi)]:
    m=mj.MjModel.from_xml_path(os.environ["CANDIDATE"]); m.opt.timestep=1/60
    d=mj.MjData(m); key=mj.mj_name2id(m,mj.mjtObj.mjOBJ_KEY,"home"); assert key>=0
    mj.mj_resetDataKeyframe(m,d,key)
    js=[mj.mj_name2id(m,mj.mjtObj.mjOBJ_JOINT,n) for n in r["names"]]
    acts=[mj.mj_name2id(m,mj.mjtObj.mjOBJ_ACTUATOR,n+"_position") for n in r["names"]]
    assert min(js+acts)>=0
    qa=m.jnt_qposadr[js]; va=m.jnt_dofadr[js]
    d.qpos[qa]=r["initial"]; d.qvel[:]=0; d.qvel[va]=r["initial_velocity"]; d.ctrl[acts]=r["initial"]
    for i,a in enumerate(acts):
        p,v=(kp,kv) if i<6 else (30000,1000)
        m.actuator_gainprm[a,0]=p; m.actuator_biasprm[a,1]=-p; m.actuator_biasprm[a,2]=-v
    mj.mj_forward(m,d)
    samples=[]
    for target in r["targets"]:
        d.ctrl[acts]=target
        for _ in range(12):
            mj.mj_step(m,d)
            samples.append({"time":float(d.time),"qpos":d.qpos[qa].tolist(),"qvel":d.qvel[va].tolist(),"force":d.actuator_force[acts].tolist(),"contacts":int(d.ncon)})
    q=np.array([s["qpos"] for s in samples]); err=q-ref
    assert q.shape==ref.shape and np.all(np.isfinite(q))
    if not np.allclose([s["time"] for s in samples],expected,rtol=0,atol=1e-6):
        raise RuntimeError("MuJoCo time mismatch or reset")
    warnings=[int(w.number) for w in d.warning]
    row={"variant":label,"warnings":warnings,"arm_rmse_deg":np.rad2deg(np.sqrt(np.mean(err[:,:6]**2,axis=0))).tolist(),"arm_max_deg":np.rad2deg(np.max(np.abs(err[:,:6]),axis=0)).tolist(),"finger_rmse_mm":(1000*np.sqrt(np.mean(err[:,6:]**2,axis=0))).tolist(),"samples":samples}
    results.append(row); print({k:v for k,v in row.items() if k!="samples"})
(out/"comparison.json").write_text(json.dumps({"results":results,"status":"DIAGNOSTIC_ONLY"},indent=2,allow_nan=False))
