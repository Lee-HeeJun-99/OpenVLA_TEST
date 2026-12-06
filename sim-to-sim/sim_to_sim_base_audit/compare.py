import os,json,csv
from pathlib import Path
import numpy as np
import mujoco as mj
out=Path(os.environ['RESPONSE_DIR']); r=json.loads((out/'isaac_grasp.json').read_text()); samples=r['samples']
m=mj.MjModel.from_xml_path(os.environ['CANDIDATE']); d=mj.MjData(m)
def ident(kind,name):
 i=mj.mj_name2id(m,kind,name)
 if i<0: raise ValueError(name)
 return i
J=mj.mjtObj.mjOBJ_JOINT; B=mj.mjtObj.mjOBJ_BODY; G=mj.mjtObj.mjOBJ_GEOM
js=[ident(J,n) for n in r['names']]; qa=m.jnt_qposadr[js]; va=m.jnt_dofadr[js]
objects={n:m.jnt_qposadr[ident(J,n+'_free')] for n in r['initial_objects']}; cube=ident(B,'Cube_7cm'); link=ident(B,'link_6'); fingers={ident(B,n):n for n in ('tool1_1','tool1_2')}
active=lambda g: bool(m.geom_contype[g] or m.geom_conaffinity[g])
fg=[g for g in range(m.ngeom) if m.geom_bodyid[g] in fingers and active(g)]; cg=[g for g in range(m.ngeom) if m.geom_bodyid[g]==cube and active(g)]
assert fg and cg
# Use actual reference poses, not commands. No time integration or claimed force matching.
for g in fg+cg: m.geom_margin[g]=0; m.geom_gap[g]=0.03
k=next(i for i,s in enumerate(samples) if s['phase']=='lift'); start=next(i for i,s in enumerate(samples) if s['phase']=='close'); end=next(i for i,s in enumerate(samples) if s['phase']=='lift_hold')
ids=sorted(set(range(start,end,3))|set(range(k-5,k+31))|{k-1,len(samples)-1})
rows=[]; pairs=[]; contacts=[]
base=ident(B,"base")
corrected=os.environ.get("BASE_CORRECTED")=="1"
prefix="corrected_" if corrected else "raw_"
for i in ids:
 s=samples[i]; mj.mj_resetData(m,d); d.qpos[qa]=s['qpos']; d.qvel[:]=0
 for n,a in objects.items():
  p,q=s['objects'][n]; d.qpos[a:a+7]=np.r_[p,q]
 mj.mj_forward(m,d)
 if corrected:
  T=np.eye(4); T[:3,:3]=d.xmat[base].reshape(3,3); T[:3,3]=d.xpos[base]
  A=np.asarray(s['base_matrix']); assert np.allclose(A[:3,:3].T@A[:3,:3],np.eye(3),atol=1e-5)
  D=T@np.linalg.inv(A); rot=np.ascontiguousarray(D[:3,:3]); dq=np.zeros(4); mj.mju_mat2Quat(dq,rot.ravel())
  for n,a in objects.items():
   d.qpos[a:a+3]=rot@d.qpos[a:a+3]+D[:3,3]; q=np.zeros(4); mj.mju_mulQuat(q,dq,d.qpos[a+3:a+7].copy()); d.qpos[a+3:a+7]=q
  mj.mj_forward(m,d)
 R=d.xmat[link].reshape(3,3); c=d.xpos[cube]; local=R.T@(c-d.xpos[link]); row=dict(index=i,time=s['time'],phase=s['phase'],isaac_base_matrix=s['base_matrix'],mujoco_base_xyz=d.xpos[base].tolist(),cube_link6_xyz_m=local.tolist(),finger_q_m=d.qpos[qa[6:]].tolist())
 for b,n in fingers.items(): row[n+'_xyz_link6_m']=(R.T@(d.xpos[b]-d.xpos[link])).tolist()
 for g in fg:
  for h in cg:
   segment=np.zeros(6); dist=float(mj.mj_geomDistance(m,d,g,h,0.05,segment)); pairs.append(dict(index=i,time=s['time'],phase=s['phase'],finger=fingers[int(m.geom_bodyid[g])],geom=mj.mj_id2name(m,G,g),cube_geom=int(h),distance_m=dist,within_query_range=dist<0.05,nearest_points_m=segment.tolist() if dist<0.05 else None))
 for ci in range(d.ncon):
  co=d.contact[ci]; g,h=int(co.geom1),int(co.geom2)
  if not ((g in fg and h in cg) or (h in fg and g in cg)): continue
  contacts.append(dict(index=i,time=s['time'],phase=s['phase'],finger=fingers[int(m.geom_bodyid[g if g in fg else h])],distance_m=float(co.dist),position_world_m=co.pos.tolist(),normal_world_finger_to_cube=(np.asarray(co.frame[:3])*(1 if g in fg else -1)).tolist(),active=bool(co.efc_address>=0)))
 rows.append(row)
def savecsv(name,rows):
 if not rows: return
 with (out/(prefix+name)).open('w',newline='') as f:
  w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
savecsv('distances.csv',pairs);savecsv('contacts.csv',contacts)
# Pose audit explicitly preserves native collision approximation and does not use generated contact forces.
summary={}
for phase in ('close','close_hold','lift','final_hold'):
 for name in fingers.values():
  a=[x['distance_m'] for x in pairs if x['phase']==phase and x['finger']==name and x['within_query_range']]
  c=[x['distance_m'] for x in contacts if x['phase']==phase and x['finger']==name]
  summary[phase+'/'+name]={'distance_query_min_m':min(a) if a else None,'distance_query_max_m':max(a) if a else None,'contact_min_m':min(c) if c else None,'contact_count':len(c)}
(out/(prefix+'geometry.json')).write_text(json.dumps(dict(note='Static MuJoCo collision geometry evaluated at recorded Isaac actual joint and object poses; no dynamic stepping; base correction enabled only in corrected output; 30 mm diagnostic gap only; distance query may return cutoff if unsupported/outside range; no Isaac collision witness points or forces available.',samples=rows,summary=summary,geom_info=[dict(id=int(g),name=mj.mj_id2name(m,G,g),body=int(m.geom_bodyid[g]),type=int(m.geom_type[g]),size=m.geom_size[g].tolist()) for g in fg+cg]),indent=2,allow_nan=False))
