import os,json,itertools
from pathlib import Path
import numpy as np
import mujoco as mj
out=Path(os.environ['OUT']); a=json.loads((out/'isaac_collision.json').read_text());m=mj.MjModel.from_xml_path(str(out/'state.xml'));d=mj.MjData(m);mj.mj_kinematics(m,d)
def name(kind,i):return mj.mj_id2name(m,kind,int(i))
def transform(v,T):return v@T[:3,:3].T+T[:3,3]
# Fixed Fibonacci directions plus axes. This is sampled support, not a proof of exact hull topology.
n=4096; k=np.arange(n); z=1-2*(k+.5)/n; theta=k*np.pi*(3-np.sqrt(5)); rr=np.sqrt(1-z*z); D=np.vstack([np.c_[rr*np.cos(theta),rr*np.sin(theta),z],np.eye(3),-np.eye(3)])
def support(v):
 v=np.asarray(v,dtype=float);assert v.ndim==2 and v.shape[1]==3 and len(v)>0 and np.isfinite(v).all()
 return np.concatenate([(v@D[i:i+256].T).max(axis=0) for i in range(0,len(D),256)])
def delta(x,y):return float(np.max(np.abs(x-y)))
M=[]; primitives=[]
for i in range(m.ngeom):
 if not (m.geom_contype[i] or m.geom_conaffinity[i]):continue
 b=int(m.geom_bodyid[i]); typ=int(m.geom_type[i]); row={'id':i,'name':name(mj.mjtObj.mjOBJ_GEOM,i),'body':name(mj.mjtObj.mjOBJ_BODY,b),'type':typ,'contype':int(m.geom_contype[i]),'conaffinity':int(m.geom_conaffinity[i]),'size':m.geom_size[i].tolist(),'world_pos':d.geom_xpos[i].tolist(),'world_mat':d.geom_xmat[i].reshape(3,3).tolist()}
 if typ!=int(mj.mjtGeom.mjGEOM_MESH):primitives.append(row);continue
 mid=int(m.geom_dataid[i]);start=int(m.mesh_vertadr[mid]);count=int(m.mesh_vertnum[mid]);v=np.asarray(m.mesh_vert[start:start+count],float);R=d.xmat[b].reshape(3,3); v=(v@d.geom_xmat[i].reshape(3,3).T+d.geom_xpos[i]-d.xpos[b])@R
 row['vertices_link_m']=v.tolist();M.append(row)
(out/'mujoco_collision.json').write_text(json.dumps({'meshes':M,'primitives':primitives},indent=2))
A=[x for x in a['rows'] if x['enabled'] and x['type']=='Mesh' and x['link'] and 'mesh_to_link' in x]; B=[]
for x in A:
 T=np.asarray(x['mesh_to_link']);scale=a['meters_per_unit'];raw=transform(np.asarray(x['raw_local_vertices']),T)*scale
 B.append((x,T,support(raw)))
rows=[]; unmatched=[]; limit=1e-6; cooked_limit=0.0001
for link in sorted(set([x[0]['link'] for x in B]+[x['body'] for x in M])):
 aa=[x for x in B if x[0]['link']==link];bb=[x for x in M if x['body']==link]
 if len(aa)!=len(bb) or not aa or len(aa)>8:unmatched.append({'link':link,'isaac':len(aa),'mujoco':len(bb)});continue
 bs=[support(x['vertices_link_m']) for x in bb]; costs=np.array([[delta(x[2],s) for s in bs] for x in aa]); perms=sorted((sum(costs[i,j] for i,j in enumerate(p)),p) for p in itertools.permutations(range(len(bb)))); best,p=perms[0]; ambiguous=bool(len(perms)>1 and perms[1][0]-best<=limit)
 for i,j in enumerate(p):
  x,T,raw=aa[i]; y=bb[j]; h=x['hulls']; row={'link':link,'isaac_path':x['path'],'mujoco_geom':y['name'],'approximation':x['approximation'],'raw_support_max_m':float(costs[i,j]),'mapping_ambiguous':ambiguous,'hull_count':len(h),'cooked_support_max_m':None,'pass_sampled':False}
  if len(h)==1 and h[0]['num_polygons']>0:
   cv=transform(np.asarray(h[0]['vertices']),T)*a['meters_per_unit']; cs=support(cv);row['cooked_support_max_m']=delta(cs,bs[j]);row['cooked_vs_raw_support_max_m']=delta(cs,raw); row['pass_sampled']=bool(not ambiguous and costs[i,j]<=limit and row['cooked_support_max_m']<=cooked_limit)
  rows.append(row)
summary={'expected_robot_meshes':18,'isaac_enabled_robot_meshes':len(A),'mujoco_collision_meshes':len(M),'matched':len(rows),'sampled_pass_count':sum(x['pass_sampled'] for x in rows),'raw_support_limit_m':limit,'cooked_sampled_support_limit_m':cooked_limit,'directions':len(D),'unmatched':unmatched,'rows':rows,'isaac_other_collision_shapes':[{'path':x['path'],'type':x['type'],'enabled':x['enabled']} for x in a['rows'] if x not in A],'mujoco_primitive_count':len(primitives),'primitive_equivalence_verified':False,'exact_contact_surface_verified':False,'physics_ticks':a['physics_ticks'],'approved_environment':False,'scope':'Sampled convex support in link frame. Compound hulls, primitives and contact surfaces not certified.'}
# Primitive geometry and pose are separate from dynamics. USD Cube size is full edge.
primitive_rows=[]
for x in a['rows']:
 if not x['enabled'] or x['type'] not in ('Cube','Plane'):continue
 n=x['path'].split('/')[-1]; matches=[y for y in primitives if y['name']==n or y['body']==n or (x['type']=='Plane' and y['name']=='floor')]
 if len(matches)!=1:
  primitive_rows.append({'path':x['path'],'matched':False});continue
 y=matches[0];T=np.asarray(x['world_matrix']);scale=a['meters_per_unit'];R=T[:3,:3];norm=np.linalg.norm(R,axis=0);R=R/norm;Mrot=np.asarray(y['world_mat']);pos=float(np.linalg.norm(T[:3,3]*scale-np.asarray(y['world_pos'])))
 row={'path':x['path'],'matched':True,'position_error_m':pos,'rotation_matrix_max_error':delta(R,Mrot),'size_error_m':None}
 if x['type']=='Cube':row['size_error_m']=delta(norm*float(x['attributes']['size'])*scale/2,np.asarray(y['size']))
 else:row['plane_normal_error']=delta(R[:,2],Mrot[:,2]);row['isaac_axis']=x['attributes'].get('axis')
 primitive_rows.append(row)
summary['primitive_rows']=primitive_rows
summary['cooked_api_interface']=a.get('cooked_api_interface')
summary['interface_inventory']=a.get('interface_inventory')
(out/'collision_summary.json').write_text(json.dumps(summary,indent=2,default=lambda x:x.item() if isinstance(x,np.generic) else str(x),allow_nan=False));print(json.dumps({k:v for k,v in summary.items() if k not in ('rows','isaac_other_collision_shapes')},indent=2))
