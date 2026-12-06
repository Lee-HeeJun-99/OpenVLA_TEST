import os,json,time,subprocess,re,hashlib,copy
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from PIL import Image
import mujoco as mj
out=Path(os.environ['OUT']); base=Path(os.environ['AUDIT_BASE']); old=Path(os.environ['AUDIT_OLD']); binary=os.environ['AUDIT_BIN']; xml=base/'benchmark.xml'; rows=json.loads((old/'frames.json').read_text()); assert len(rows)==100
m=mj.MjModel.from_xml_path(str(xml)); assert m.na==m.nmocap==0
root=ET.parse(xml).getroot(); (out/'cases').mkdir(); (out/'logs').mkdir(); (out/'images').mkdir()
name=lambda obj,i: mj.mj_id2name(m,obj,int(i)) if i>=0 else None
inventory=[]
for i in range(m.ngeom):
 mid=int(m.geom_dataid[i]) if int(m.geom_type[i])==int(mj.mjtGeom.mjGEOM_MESH) else -1; mat=int(m.geom_matid[i]); inventory.append(dict(id=i,name=name(mj.mjtObj.mjOBJ_GEOM,i),body=name(mj.mjtObj.mjOBJ_BODY,m.geom_bodyid[i]),group=int(m.geom_group[i]),mesh=name(mj.mjtObj.mjOBJ_MESH,mid),texcoord_count=int(m.mesh_texcoordnum[mid]) if mid>=0 else None,material=name(mj.mjtObj.mjOBJ_MATERIAL,mat),rgba=m.geom_rgba[i].tolist(),mat_texid=m.mat_texid[mat].tolist() if mat>=0 else None))
(out/'inventory.json').write_text(json.dumps(inventory,indent=2))
def wait(p,proc,limit=60):
 end=time.monotonic()+limit
 while not p.exists():
  if proc.poll() is not None: raise RuntimeError(f'worker exit {proc.returncode}: {p}')
  if time.monotonic()>end: raise TimeoutError(str(p))
  time.sleep(.001)
def diff(a,b):
 d=np.abs(a.astype(np.int16)-b.astype(np.int16)); return dict(mae=float(d.mean()/255),max=int(d.max()),changed_fraction=float(np.any(d!=0,axis=2).mean()),exact=bool(not d.any()))
def run(tag, model, ids, group='111000', paced=False, save=()):
 ipc=out/'cases'/tag; ipc.mkdir(); log=out/'logs'/f'{tag}.log'; proc=None; images=[]; timings=[]
 try:
  with log.open('w') as f:
   proc=subprocess.Popen([binary,str(model),str(ipc/'unused.png'),'--backend=filament','--camera=left_Camera','--width=1280','--height=720','--steps=0',f'--geomgroup={group}'],stdin=subprocess.PIPE,stdout=f,stderr=subprocess.STDOUT,text=True,env=dict(os.environ,S2S_PERSIST_DIR=str(ipc)))
   wait(ipc/'ready',proc,180); epoch=None
   for k,i in enumerate(ids):
    if paced and k==1: epoch=time.perf_counter()
    target=epoch+(k-1)*.1 if paced and k>=1 else None
    if target is not None: time.sleep(max(0,target-time.perf_counter()))
    r=rows[i]; t=time.perf_counter(); proc.stdin.write(' '.join([str(k)]+[format(float(v),'.17g') for v in [r['time'],*r['qpos'],*r['qvel'],*r['ctrl']]])+'\n'); proc.stdin.flush(); p=ipc/f'{k}.rgb'; wait(p,proc); a=np.fromfile(p,np.uint8).reshape(720,1280,3); done=time.perf_counter(); p.unlink(); images.append(a)
    timings.append(dict(frame=i,wall_ms=(done-t)*1000,render_ms=float((ipc/f'{k}.seconds').read_text())*1000,dispatch_late_ms=(t-target)*1000 if target is not None else None,completion_late_ms=(done-target)*1000 if target is not None else None))
    if k in save: Image.fromarray(a).save(out/'images'/f'{tag}_{k}.png')
   proc.stdin.write('-1\n');proc.stdin.flush(); assert proc.wait(timeout=60)==0
 finally:
  if proc is not None and proc.poll() is None: proc.kill();proc.wait()
 warnings=re.findall(r'\[instance=(\d+), primitive @ (\d+)\] missing required attributes \(([^)]+)\), declared=([^\s]+)',log.read_text(errors='replace'))
 return images,timings,dict(count=len(warnings),instances=sorted(set(int(w[0]) for w in warnings)),masks=sorted(set((w[2],w[3]) for w in warnings)))
# History experiment: same binary and XML, same exact snapshot.
seq=[0,0,25,0,50,0,99,0]; a,t,w=run('history',xml,seq,save=range(len(seq))); fresh={}; fw={}
for i in sorted(set(seq)):
 b,_,ww=run(f'fresh_{i}',xml,[i],save=[0]);fresh[i]=b[0];fw[str(i)]=ww
history=[dict(position=k,frame=i,vs_fresh=diff(a[k],fresh[i]),vs_previous_offline=diff(a[k],np.asarray(Image.open(old/'rgb'/f'{i:03d}.png').convert('RGB'))),fresh_vs_previous_offline=diff(fresh[i],np.asarray(Image.open(old/'rgb'/f'{i:03d}.png').convert('RGB')))) for k,i in enumerate(seq)]
(out/'history.json').write_text(json.dumps(dict(comparisons=history,warnings=w,fresh_warnings=fw,timing=t),indent=2));del a,fresh
# Hide all groups and isolate a single geometry with group changes only.
# If the renderer creates hidden entities too, warnings may not isolate; report that rather than guessing.
_,_,hidden=run('hidden',xml,[0],group='000000'); isolation=[]
for g in inventory:
 if g['group'] not in (0,1,2) or not g['name']:continue
 rr=copy.deepcopy(root); geoms=rr.findall('.//worldbody//geom'); matched=[x for x in geoms if x.get('name')==g['name']]; assert len(matched)==1
 for x in geoms:x.set('group','5')
 matched[0].set('group','0'); model=out/'cases'/f'geom_{g["id"]}.xml'; ET.ElementTree(rr).write(model,encoding='unicode'); mm=mj.MjModel.from_xml_path(str(model)); assert (mm.nq,mm.nv,mm.nu,mm.ngeom)==(m.nq,m.nv,m.nu,m.ngeom)
 _,_,ww=run(f'geom_{g["id"]}',model,[0],group='100000'); isolation.append(dict(geom=g,warnings=ww,extra_instances=sorted(set(ww['instances'])-set(hidden['instances'])))); (out/'isolation.json').write_text(json.dumps(dict(hidden=hidden,cases=isolation),indent=2));print('isolate',g['name'],ww['count'],flush=True)
# Real-time paced snapshot replay; first request is warm-up, no physics integration.
a,t,w=run('paced',xml,[0]+list(range(100)),paced=True,save=[1,26,51,100]); metrics=[dict(frame=i,vs_prior_persistent=diff(a[i+1],np.asarray(Image.open(base/'rgb'/f'{i:03d}.png').convert('RGB')))) for i in range(100)]; p=t[1:]; (out/'paced.json').write_text(json.dumps(dict(timing=t,comparisons=metrics,warnings=w,summary=dict(frames=len(p),deadline_misses=sum(x['completion_late_ms']>100 for x in p),p95_completion_ms=float(np.percentile([x['completion_late_ms'] for x in p],95)),max_completion_ms=max(x['completion_late_ms'] for x in p),max_dispatch_late_ms=max(x['dispatch_late_ms'] for x in p))),indent=2)); print('AUDIT COMPLETE',flush=True)
