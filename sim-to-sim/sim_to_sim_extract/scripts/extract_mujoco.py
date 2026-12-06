import os,json
from pathlib import Path
import mujoco as mj
import numpy as np
root=Path(os.environ['MUJOCO_A0509_ROOT']); m=mj.MjModel.from_xml_path(str(root/'scene.xml')); d=mj.MjData(m)
def name(t,i): return mj.mj_id2name(m,t,i)
def arr(x): return np.asarray(x).tolist()
def fields(obj,names,i=None): return {k:arr(getattr(obj,k) if i is None else getattr(obj,k)[i]) for k in names.split() if hasattr(obj,k)}
J=mj.mjtObj
result={'version':mj.__version__,'scene':str(root/'scene.xml'),'timestep':m.opt.timestep,'gravity':arr(m.opt.gravity),'bodies':[], 'joints':[], 'geoms':[], 'actuators':[], 'cameras':[], 'poses':{}}
for key,count,t,fs in [('bodies',m.nbody,J.mjOBJ_BODY,'body_parentid body_pos body_quat body_mass body_inertia body_ipos body_iquat'),('joints',m.njnt,J.mjOBJ_JOINT,'jnt_type jnt_bodyid jnt_pos jnt_axis jnt_range jnt_limited jnt_qposadr jnt_dofadr'),('geoms',m.ngeom,J.mjOBJ_GEOM,'geom_type geom_bodyid geom_pos geom_quat geom_size geom_dataid geom_rgba geom_friction geom_contype geom_conaffinity'),('actuators',m.nu,J.mjOBJ_ACTUATOR,'actuator_trntype actuator_trnid actuator_ctrlrange actuator_ctrllimited actuator_gainprm actuator_biasprm actuator_gear actuator_dynprm'),('cameras',m.ncam,J.mjOBJ_CAMERA,'cam_bodyid cam_pos cam_quat cam_fovy')]:
    for i in range(count): result[key].append({'id':i,'name':name(t,i),**fields(m,fs,i)})
home=json.loads((Path(os.environ['ISAAC_A0509_ROOT'])/'app/config/a0509_home_pose.json').read_text()); print('Home config:',home)
for label in ['zero','isaac_home']:
    mj.mj_resetData(m,d)
    if label=='isaac_home':
        # Verified values from supplied Isaac smoke report; do not silently clamp.
        q=[-3.185847520828247,-0.018473811447620392,-0.7153055667877197,0.021886058151721954,-1.9810477495193481,-3.115417078133008]
        for i,v in enumerate(q,1):
            j=mj.mj_name2id(m,J.mjOBJ_JOINT,f'joint_{i}')
            if j<0: raise RuntimeError(f'Missing joint_{i}')
            d.qpos[m.jnt_qposadr[j]]=v
    mj.mj_forward(m,d)
    result['poses'][label]={'qpos':arr(d.qpos),'body_xpos':arr(d.xpos),'body_xquat':arr(d.xquat),'joint_xaxis':arr(d.xaxis),'joint_xanchor':arr(d.xanchor),'range_violations':[name(J.mjOBJ_JOINT,j) for j in range(m.njnt) if m.jnt_limited[j] and m.jnt_type[j] in (2,3) and not m.jnt_range[j,0]<=d.qpos[m.jnt_qposadr[j]]<=m.jnt_range[j,1]]}
out=Path(os.environ['ALIGN_OUT'])/'mujoco_compiled.json'; out.write_text(json.dumps(result,indent=2,allow_nan=False)); print('MuJoCo extraction:',out)
