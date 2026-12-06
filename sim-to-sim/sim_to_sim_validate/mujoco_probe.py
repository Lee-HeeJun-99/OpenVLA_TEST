import os, json
from pathlib import Path
import mujoco as mj
import numpy as np
from PIL import Image
out = Path(os.environ['VALIDATE_DIR'])
model = mj.MjModel.from_xml_path(os.environ['CANDIDATE'])
data = mj.MjData(model)
ref = json.loads((out/'isaac_probe.json').read_text())
mj.mj_resetDataKeyframe(model, data, 0)
for name, q in zip(ref['joint_names'], ref['qpos']):
    idx = mj.mj_name2id(model, mj.mjtObj.mjOBJ_JOINT, name)
    assert idx >= 0, name
    data.qpos[model.jnt_qposadr[idx]] = q
for i in range(model.nu):
    j = model.actuator_trnid[i,0]
    data.ctrl[i] = data.qpos[model.jnt_qposadr[j]]
mj.mj_forward(model,data)
def pose(p,r):
    return {'position':np.asarray(p).tolist(),'rotation_matrix':np.asarray(r).reshape(3,3).tolist()}
poses = {}
for name in ('base','link_1','link_2','link_3','link_4','link_5','link_6','tool1_1','tool1_2'):
    i = mj.mj_name2id(model,mj.mjtObj.mjOBJ_BODY,name)
    if i >= 0: poses[name]=pose(data.xpos[i],data.xmat[i])
i=mj.mj_name2id(model,mj.mjtObj.mjOBJ_SITE,'tool0')
poses['tool0']=pose(data.site_xpos[i],data.site_xmat[i])
image_dir=Path(os.environ['VALIDATE_IMAGE_DIR'])
with mj.Renderer(model,height=720,width=1280) as renderer:
    for name in ('left_Camera','right_Camera'):
        i=mj.mj_name2id(model,mj.mjtObj.mjOBJ_CAMERA,name)
        poses[name]=pose(data.cam_xpos[i],data.cam_xmat[i])
        renderer.update_scene(data,camera=name)
        Image.fromarray(renderer.render()).save(image_dir/('mujoco_'+name+'.png'))
comparisons={}
for path, mat in ref['usd_world_matrices_column'].items():
    name=path.rsplit('/',1)[-1]
    if name not in poses: continue
    mat=np.array(mat); p=poses[name]
    # Compare rotations after removing scale; flag reflections rather than hiding them.
    u,s,v=np.linalg.svd(mat[:3,:3]); R=u@v
    item={'position_error_m':float(np.linalg.norm(mat[:3,3]-p['position'])),
          'usd_scale_singular_values':s.tolist(),'usd_rotation_determinant':float(np.linalg.det(R))}
    if np.linalg.det(R)>0:
        item['rotation_error_deg']=float(np.degrees(np.arccos(np.clip((np.trace(R.T@np.array(p['rotation_matrix']))-1)/2,-1,1))))
    comparisons[path]=item
result={'status':'DIAGNOSTIC_ONLY','poses':poses,'usd_comparisons':comparisons,
        'planner_ee_vs_tool0_position_m':float(np.linalg.norm(np.array(ref['planner_ee_position'])-poses['tool0']['position']))}
(out/'mujoco_probe.json').write_text(json.dumps(result,indent=2))
print(json.dumps(result,indent=2))
