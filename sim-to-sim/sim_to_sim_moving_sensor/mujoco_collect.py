import os,json,hashlib,time
from pathlib import Path
import numpy as np
import mujoco as mj
from PIL import Image
out=Path(os.environ['RESPONSE_DIR']); src=Path(os.environ['CANDIDATE']); (out/'mujoco_rgb').mkdir(exist_ok=True)
r=json.loads((out/'isaac_frames.json').read_text()); cfg=json.loads((out/'isaac_config.json').read_text()); assert len(r)==100
m=mj.MjModel.from_xml_path(str(src)); d=mj.MjData(m)
def ident(kind,n):
    i=mj.mj_name2id(m,kind,n); assert i>=0,n; return i
J=mj.mjtObj.mjOBJ_JOINT; B=mj.mjtObj.mjOBJ_BODY; A=mj.mjtObj.mjOBJ_ACTUATOR; S=mj.mjtObj.mjOBJ_SITE; C=mj.mjtObj.mjOBJ_CAMERA
js=[ident(J,n) for n in cfg['names']]; qa=m.jnt_qposadr[js]; va=m.jnt_dofadr[js]; acts=[ident(A,n+'_position') for n in cfg['names']]
cam=ident(C,'left_Camera'); ee=ident(S,'tool0'); base=ident(B,'base'); objects={n:ident(J,n+'_free') for n in r[0]['state']['objects']}; bodies={n:ident(B,n) for n in objects}
original_dt=float(m.opt.timestep); m.opt.timestep=1/600
# Initial condition only. No pose writes during the simulated sequence.
mj.mj_resetData(m,d); initial=r[0]['state']; d.qpos[qa]=initial['qpos']; d.qvel[va]=initial['qvel']; d.ctrl[acts]=r[0]['command']
for n,j in objects.items():
    a=m.jnt_qposadr[j]; p,q=initial['objects'][n]; q=np.asarray(q); d.qpos[a:a+7]=np.r_[p,q/np.linalg.norm(q)]
mj.mj_forward(m,d)
def mat(p,R):
    T=np.eye(4); T[:3,:3]=np.asarray(R).reshape(3,3); T[:3,3]=p; return T.tolist()
def state():
    return dict(qpos=d.qpos[qa].tolist(),qvel=d.qvel[va].tolist(),objects={n:[d.xpos[b].tolist(),d.xquat[b].tolist()] for n,b in bodies.items()},camera_matrix=mat(d.cam_xpos[cam],d.cam_xmat[cam]),ee_matrix=mat(d.site_xpos[ee],d.site_xmat[ee]),base_matrix=mat(d.xpos[base],d.xmat[base]))
(out/'mujoco_config.json').write_text(json.dumps(dict(source=str(src),source_sha256=hashlib.sha256(src.read_bytes()).hexdigest(),source_timestep=original_dt,runtime_timestep=float(m.opt.timestep),frequency=10,controller_parameters_modified=False,constant_initial_joint_target=True,object_initial_velocity_assumed_zero=True,base_original_fixed=True,diagnostic_marker=True),indent=2))
rows=[]
history=json.loads((out/'isaac_history.json').read_text()); commands={x['tick']:x['command'] for x in history}
point=d.cam_xpos[cam]+d.cam_xmat[cam].reshape(3,3)@np.array([0.,0.,-.45])
K=np.asarray(cfg['K'],dtype=float)
# Use compiled camera calibration where available; otherwise fovy pinhole.
if np.all(m.cam_sensorsize[cam]>0) and np.all(m.cam_intrinsic[cam,:2]>0):
    sx,sy=m.cam_sensorsize[cam]; fx,fy,px,py=m.cam_intrinsic[cam]; K=np.array([[fx/sx*1280,0,640+px/sx*1280],[0,fy/sy*720,360-py/sy*720],[0,0,1]])
else:
    f=360/np.tan(np.deg2rad(m.cam_fovy[cam])/2); K=np.array([[f,0,640],[0,f,360],[0,0,1]])
mc=json.loads((out/'mujoco_config.json').read_text()); mc.update(K=K.tolist(),marker_world=point.tolist(),constant_initial_joint_target=False); (out/'mujoco_config.json').write_text(json.dumps(mc,indent=2))

try:
    with mj.Renderer(m,height=720,width=1280) as renderer:
        for k in range(100):
            if k:
                for j in range(6):
                    d.ctrl[acts]=commands[r[k-1]['tick']+j+1]
                    for _ in range(10): mj.mj_step(m,d)
            mj.mj_forward(m,d); assert np.isfinite(d.qpos).all() and np.isfinite(d.qvel).all()
            t=float(d.time); s=state(); phase=k%2; renderer.update_scene(d,camera='left_Camera')
            # Decorative scene geometry only, no collision or model mutation.
            sc=renderer.scene; assert sc.ngeom<sc.maxgeom
            pos=point
            g=sc.geoms[sc.ngeom]; mj.mjv_initGeom(g,mj.mjtGeom.mjGEOM_SPHERE,np.array([.015,.015,.015]),np.asarray(pos),np.eye(3).ravel(),np.array([1.,0.,1.,1.],dtype=np.float32)); sc.ngeom+=1
            w=time.perf_counter(); a=renderer.render().copy(); elapsed=time.perf_counter()-w
            assert a.shape==(720,1280,3); roi=a[320:400,600:680].astype(float); mag=float(np.mean((roi[:,:,0]-roi[:,:,1]>45)&(roi[:,:,2]-roi[:,:,1]>45)))
            f=f'mujoco_rgb/{k:03d}.png'; Image.fromarray(a).save(out/f)
            rows.append(dict(frame_id=k,target_time=k/10,tick=k*60,time=t,sha256=hashlib.sha256(a.tobytes()).hexdigest(),image=f,marker_phase=phase,center_rgb=roi.mean(axis=(0,1)).tolist(),center_magenta_fraction=mag,state=s,render_wall_s=elapsed,warnings=sum(int(w.number) for w in d.warning)))
            if k%10==0: (out/'mujoco_frames.json').write_text(json.dumps(rows,allow_nan=False)); print('sensor frame',k,flush=True)
        for _ in range(60): mj.mj_step(m,d)
        assert abs(d.time-10)<1e-6
finally:
    (out/'mujoco_frames.json').write_text(json.dumps(rows,allow_nan=False))
