import json,os,hashlib
from pathlib import Path
import numpy as np
import mujoco as mj
out=Path(os.environ['RESPONSE_DIR']); src=Path(os.environ['CANDIDATE']); m=mj.MjModel.from_xml_path(str(src)); d=mj.MjData(m); mj.mj_forward(m,d)
x=json.loads((out/'source_geometry.json').read_text()); usd=json.loads((out/'isaac_render_inputs.json').read_text()); p={a['path']:a for a in usd['prims']}
def geom_id(n): return mj.mj_name2id(m,mj.mjtObj.mjOBJ_GEOM,n)
def attr(path,key): return p[path]['attributes'][key]['value']
def world_points(r):
 v=np.asarray(r['points'],float); return (np.c_[v,np.ones(len(v))]@np.asarray(r['world_matrix_row_vector'],float))[:,:3]
report={'model_sha256':hashlib.sha256(src.read_bytes()).hexdigest(),'physics_steps':0,'controller_changed':False,'geometry_changed':False,'surface':{},'static_collision':x['static_collision'],'table':{},'base':{},'mujoco_collision_meshes':[]}
for path,gn in [('/World/Environment/Table/TopWoodSurface','Top'),('/World/GroundPlane/CollisionMesh','floor')]:
 r=x['meshes'][path]; v=world_points(r); g=geom_id(gn); assert g>=0
 report['surface'][gn]={'source_path':path,'source_bounds_m':[v.min(0).tolist(),v.max(0).tolist()],'source_vertices':len(v),'source_faces':len(r['face_counts']),'source_uv':r.get('uv'),'mujoco_geom_type':int(m.geom_type[g]),'mujoco_geom_size':m.geom_size[g].tolist(),'mujoco_material_id':int(m.geom_matid[g]),'status':'UV_MAPPING_NOT_YET_EQUIVALENT'}
for name in ['Top','LegFrontLeft','LegFrontRight','LegBackLeft','LegBackRight']:
 path='/World/Environment/Table/'+name; g=geom_id(name); assert g>=0
 T=np.asarray(p[path]['world_matrix_row_vector']); size=float(attr(path,'size')); extent=np.linalg.norm(T[:3,:3],axis=1)*size/2
 report['table'][name]={'source_world_center_m':T[3,:3].tolist(),'mujoco_world_center_m':d.geom_xpos[g].tolist(),'center_error_mm':float(np.linalg.norm(T[3,:3]-d.geom_xpos[g])*1000),'source_halfsize_m':extent.tolist(),'mujoco_halfsize_m':m.geom_size[g].tolist(),'halfsize_error_mm':float(np.max(np.abs(extent-m.geom_size[g]))*1000),'mujoco_friction':m.geom_friction[g].tolist()}
path='/World/a0509/base/FixedJoint'; b=mj.mj_name2id(m,mj.mjtObj.mjOBJ_BODY,'base'); anchor=np.asarray(attr(path,'physics:localPos0')); report['base']={'source_fixed_joint_world_anchor_m':anchor.tolist(),'source_fixed_joint_local_anchor_m':attr(path,'physics:localPos1'),'source_fixed_joint_rot0':attr(path,'physics:localRot0'),'source_fixed_joint_rot1':attr(path,'physics:localRot1'),'mujoco_base_position_m':d.xpos[b].tolist(),'mujoco_base_quat_wxyz':d.xquat[b].tolist(),'runtime_source_base_matrix':p['/World/a0509/base']['world_matrix_row_vector'],'nominal_anchor_error_mm':float(np.linalg.norm(anchor-d.xpos[b])*1000),'note':'Anchor comparison only; runtime fixed-joint deflection is not a coordinate calibration.'}
for g in range(m.ngeom):
 if not m.geom_contype[g] and not m.geom_conaffinity[g]:continue
 mid=int(m.geom_dataid[g]); r={'geom_id':g,'name':mj.mj_id2name(m,mj.mjtObj.mjOBJ_GEOM,g),'body':mj.mj_id2name(m,mj.mjtObj.mjOBJ_BODY,int(m.geom_bodyid[g])),'type':int(m.geom_type[g]),'friction':m.geom_friction[g].tolist(),'margin':float(m.geom_margin[g]),'gap':float(m.geom_gap[g]),'contype':int(m.geom_contype[g]),'conaffinity':int(m.geom_conaffinity[g])}
 if m.geom_type[g]==mj.mjtGeom.mjGEOM_MESH and mid>=0:
  start=int(m.mesh_vertadr[mid]); n=int(m.mesh_vertnum[mid]); v=m.mesh_vert[start:start+n]; r.update(mesh=mj.mj_id2name(m,mj.mjtObj.mjOBJ_MESH,mid),vertices=n,compiled_mesh_bounds_m=[v.min(0).tolist(),v.max(0).tolist()])
 report['mujoco_collision_meshes'].append(r)
report['source_collision_meshes']=[{'path':k,'vertices':len(v['points']),'faces':len(v['face_counts'])} for k,v in x['meshes'].items() if 'PhysicsCollisionAPI' in v['schemas']]
(out/'geometry_comparison.json').write_text(json.dumps(report,indent=2)); print('Geometry report written; environment not approved.')
