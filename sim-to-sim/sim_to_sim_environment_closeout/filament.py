import os,json,hashlib
from pathlib import Path
import mujoco as mj
import numpy as np
from PIL import Image
out=Path(os.environ['RESPONSE_DIR']); src=Path(os.environ['SOURCE']); m=mj.MjModel.from_xml_path(str(src)); d=mj.MjData(m)
r=json.loads(Path(os.environ['SNAPSHOTS']).read_text()); s=next(x for x in r['snapshots'] if x['phase']=='approach')
def ident(k,n):
 i=mj.mj_name2id(m,k,n); assert i>=0,n; return i
J=mj.mjtObj.mjOBJ_JOINT; B=mj.mjtObj.mjOBJ_BODY
mj.mj_resetData(m,d); d.qpos[m.jnt_qposadr[[ident(J,n) for n in r['names']]]]=s['qpos']
for n,(p,q) in s['objects'].items():
 a=m.jnt_qposadr[ident(J,n+'_free')]; d.qpos[a:a+7]=np.r_[p,q]
b=ident(B,'base'); T=np.asarray(s['matrices']['base']); R=T[:3,:3]; R=R/np.linalg.norm(R,axis=0); q=np.zeros(4); mj.mju_mat2Quat(q,np.ascontiguousarray(R).ravel()); m.body_pos[b]=T[:3,3]; m.body_quat[b]=q
mj.mj_forward(m,d)
import sys, traceback, importlib.util
case=sys.argv[1]
report={'case':case,'version':mj.__version__,'source_sha256':hashlib.sha256(src.read_bytes()).hexdigest(),'physics_steps':0,'status':'BLOCKED'}
try:
 from mujoco import mjrf
 from mujoco.rendering.filament import model_scene, renderer
 if case=='intensity': m.light_intensity[:]*=.5
 elif case=='roughness': m.mat_roughness[:]=.1
 elif case=='metallic': m.mat_metallic[:]=.8
 elif case!='baseline': raise ValueError(case)
 report['light_intensity']=m.light_intensity.tolist(); report['mat_roughness']=m.mat_roughness.tolist(); report['mat_metallic']=m.mat_metallic.tolist()
 ctx=mjrf.Context(mjrf.ContextConfig())
 ren=renderer.Renderer(ctx)
 ms=model_scene.ModelScene(ctx,m,ren.scene('scn'))
 pixels=np.empty((720,1280,3),dtype=np.uint8)
 ren.target('out',pixels); ms.update(d)
 cam=mj.MjvCamera(); mj.mjv_defaultFreeCamera(m,cam); cam.type=int(mj.mjtCamera.mjCAMERA_FIXED); cam.fixedcamid=ident(mj.mjtObj.mjOBJ_CAMERA,'left_Camera')
 view=renderer.View(scene='scn',target='out',camera=mj.mjv_camera2GLCamera(m,d,cam))
 ren.render([view]); Image.fromarray(pixels).save(out/(case+'.png'))
 report['image_std']=float(pixels.std()); report['status']='RENDERED' if pixels.std()>1 else 'INVALID_IMAGE'
except Exception as e: report['error']=repr(e); report['traceback']=traceback.format_exc()
finally: (out/(case+'.json')).write_text(json.dumps(report,indent=2))
