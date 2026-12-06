import json, math, os, re, sys
from pathlib import Path
import xml.etree.ElementTree as E
import numpy as np
import mujoco as mj
from PIL import Image
root=Path(__file__).parent
ref=json.load(open(root/'reference.json')); home=json.load(open(root/'home.json'))
p={x['path']:x for x in ref['prims']}; prefix='/World/a0509/'
out=Path(sys.argv[1]); dataout=Path(sys.argv[2]); out.mkdir(parents=True,exist_ok=True); dataout.mkdir(parents=True,exist_ok=True)
entries=json.load(open(out/'meshes/manifest.json'))
def fmt(x): return ' '.join(f'{float(v):.12g}' for v in np.atleast_1d(x))
def q(s): return np.array([float(v) for v in re.findall(r'[-+]?(?:\d*\.\d+|\d+)(?:[eE][-+]?\d+)?',s)])
def quat(R):
 u,_,v=np.linalg.svd(R); r=u@v
 if np.linalg.det(r)<0: raise ValueError('reflection')
 z=np.zeros(4); mj.mju_mat2Quat(z,np.ascontiguousarray(r).ravel()); return z
def matrix(path): return np.array(p[path]['world_matrix_row_vector'])
def pose(path,parent=None):
 a=matrix(path) if parent is None else matrix(path)@np.linalg.inv(matrix(parent)); return a[3,:3],quat(a[:3,:3].T)
def add(parent,tag,**kw): return E.SubElement(parent,tag,{k:str(v) for k,v in kw.items()})
def inertial(body,path):
 a=p[path]['attributes']; add(body,'inertial',pos=fmt(a['physics:centerOfMass']),quat=fmt(q(a['physics:principalAxes'])),mass=a['physics:mass'],diaginertia=fmt(a['physics:diagonalInertia']))
xml=E.Element('mujoco',model='isaac_aligned_candidate'); add(xml,'compiler',angle='radian',autolimits='true',fusestatic='false'); add(xml,'option',timestep=1/60,integrator='implicitfast',gravity='0 0 -9.81'); visual=add(xml,'visual'); add(visual,'global',offwidth=1280,offheight=720); add(visual,'map',znear=.05,zfar=100); add(xml,'statistic',extent=1)
asset=add(xml,'asset'); world=add(xml,'worldbody'); actuator=add(xml,'actuator'); contact=add(xml,'contact'); bodies={}; joints=[]
base=add(world,'body',name='base'); bodies[prefix+'base']=base
# Fixed base does not contribute to moving-body inertia.
for i in list(range(1,7))+[7,8]:
 name=f'joint_{i}' if i<=6 else f'gripper_joint_{i-6}'; j=p[prefix+'joints/'+name]; a=j['attributes']; parent=j['relationships']['physics:body0'][0]; child=j['relationships']['physics:body1'][0]
 if np.linalg.norm(a['physics:localPos1'])>1e-8 or not np.allclose(q(a['physics:localRot1']),[1,0,0,0]): raise ValueError('Unsupported nonidentity child joint frame '+name)
 body=add(bodies[parent],'body',name=child.split('/')[-1],pos=fmt(a['physics:localPos0']),quat=fmt(q(a['physics:localRot0']))); bodies[child]=body; inertial(body,child)
 slide=i>6; lim=np.array([a['physics:lowerLimit'],a['physics:upperLimit']]); lim=lim if slide else np.deg2rad(lim)
 axis={'X':'1 0 0','Y':'0 1 0','Z':'0 0 1'}[a['physics:axis']]
 add(body,'joint',name=name,type='slide' if slide else 'hinge',axis=axis,range=fmt(lim)); joints.append(name)
 # Candidate only: controller gains deliberately not identified across engines.
 add(actuator,'position',name=name+'_position',joint=name,kp=100 if slide else 100,kv=10,ctrlrange=fmt(lim))
# USD articulation disables self-collision. Filter via collision bits, retain robot-world and robot-object contacts.
for e in entries:
 if e['owner'] not in bodies: raise ValueError('Unknown mesh owner '+e['owner'])
 add(asset,'mesh',name=e['name'],file=e['file']); collision=e['mode']=='collisions'
 color=e['color'] or [.65,.65,.65]
 add(bodies[e['owner']],'geom',name=e['name'],type='mesh',mesh=e['name'],contype=2 if collision else 0,conaffinity=1 if collision else 0,group=3 if collision else 0,rgba=fmt([*color,0 if collision else 1]),density=0)
tool=prefix+'link_6/tool0'; pos,rot=pose(tool,prefix+'link_6'); wrist=bodies[prefix+'link_6']; add(wrist,'site',name='tool0',pos=fmt(pos),quat=fmt(rot),size='.001',rgba='0 0 0 0')
for name in ['left_Camera','right_Camera']:
 path=tool+'/'+name; a=p[path]['attributes']; pos,rot=pose(path,prefix+'link_6'); fovy=math.degrees(2*math.atan(a['verticalAperture']/(2*a['focalLength'])))
 add(wrist,'camera',name=name,pos=fmt(pos),quat=fmt(rot),fovy=fovy)
for path,x in p.items():
 if x['type']!='Cube' or not(path.startswith('/World/Environment/Table/') or path.startswith('/World/Environment/Objects/') or path=='/World/Cube_7cm'): continue
 a=x['attributes']; M=matrix(path); scales=np.linalg.norm(M[:3,:3],axis=1); rot=quat((M[:3,:3]/scales[:,None]).T); color=a['primvars:displayColor'][0]; name=path.split('/')[-1]; sz=scales*a['size']/2
 if 'physics:mass' in a:
  b=add(world,'body',name=name,pos=fmt(M[3,:3]),quat=fmt(rot)); add(b,'freejoint',name=name+'_free'); add(b,'geom',type='box',size=fmt(sz),mass=a['physics:mass'],rgba=fmt([*color,1]),contype=1,conaffinity=3)
 else: add(world,'geom',name=name,type='box',pos=fmt(M[3,:3]),quat=fmt(rot),size=fmt(sz),rgba=fmt([*color,1]),contype=1,conaffinity=3)
add(world,'geom',name='floor',type='plane',size='5 5 .1',rgba='.4 .4 .4 1',contype=1,conaffinity=3); add(world,'light',pos='0 0 3',dir='0 0 -1',directional='true')
E.indent(xml); modelpath=out/'scene.xml'; E.ElementTree(xml).write(modelpath,encoding='unicode'); m=mj.MjModel.from_xml_path(str(modelpath)); d=mj.MjData(m)
for name,value in zip(home['joint_names'],home['joint_positions_rad']):
 i=mj.mj_name2id(m,mj.mjtObj.mjOBJ_JOINT,name); d.qpos[m.jnt_qposadr[i]]=value
for i,name in enumerate(joints):
 j=mj.mj_name2id(m,mj.mjtObj.mjOBJ_JOINT,name); d.ctrl[i]=d.qpos[m.jnt_qposadr[j]]
mj.mj_forward(m,d)
# Save keyframe including free body poses and control targets.
key=add(xml,'keyframe'); add(key,'key',name='home',qpos=fmt(d.qpos),ctrl=fmt(d.ctrl)); E.indent(xml); E.ElementTree(xml).write(modelpath,encoding='unicode')
report={'status':'CANDIDATE_ONLY','model':str(modelpath),'nbody':m.nbody,'njnt':m.njnt,'nu':m.nu,'ncam':m.ncam,'timestep':m.opt.timestep,'home_qpos':d.qpos.tolist(),'mesh_count':len(entries),'nontri_faces':sum(e['nontri_faces'] for e in entries),'poses':{}}
for name,kind,positions,rotations in [('tool0',mj.mjtObj.mjOBJ_SITE,d.site_xpos,d.site_xmat),('left_Camera',mj.mjtObj.mjOBJ_CAMERA,d.cam_xpos,d.cam_xmat),('right_Camera',mj.mjtObj.mjOBJ_CAMERA,d.cam_xpos,d.cam_xmat)]:
 i=mj.mj_name2id(m,kind,name); report['poses'][name]={'position_m':positions[i].tolist(),'rotation_matrix':rotations[i].reshape(3,3).tolist()}
with mj.Renderer(m,height=720,width=1280) as r:
 for camera in ['left_Camera','right_Camera']:
  r.update_scene(d,camera=camera); rgb=r.render().copy(); Image.fromarray(rgb).save(dataout/(camera+'.png')); report[camera+'_pixel_std']=float(rgb.std())
(out/'candidate_report.json').write_text(json.dumps(report,indent=2)); print(json.dumps(report,indent=2))
