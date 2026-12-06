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
def run(tag, model, ids, group='111000', paced=False, save=(), executable=binary, dither=0, uv=0):
 ipc=out/'cases'/tag; ipc.mkdir(); log=out/'logs'/f'{tag}.log'; proc=None; images=[]; timings=[]
 try:
  with log.open('w') as f:
   proc=subprocess.Popen([executable,str(model),str(ipc/'unused.png'),'--backend=filament','--camera=left_Camera','--width=1280','--height=720','--steps=0',f'--geomgroup={group}'],stdin=subprocess.PIPE,stdout=f,stderr=subprocess.STDOUT,text=True,env=dict(os.environ,S2S_PERSIST_DIR=str(ipc),S2S_DITHER_OFF=str(dither),S2S_UV_FALLBACK=str(uv)))
   wait(ipc/'ready',proc,180); epoch=None
   for k,i in enumerate(ids):
    if paced and k==5: epoch=time.perf_counter()
    target=epoch+(k-5)*.1 if paced and k>=5 else None
    if target is not None: time.sleep(max(0,target-time.perf_counter()))
    r=rows[i]; t=time.perf_counter(); proc.stdin.write(' '.join([str(k)]+[format(float(v),'.17g') for v in [r['time'],*r['qpos'],*r['qvel'],*r['ctrl']]])+'\n'); proc.stdin.flush(); p=ipc/f'{k}.rgb'; wait(p,proc); a=np.fromfile(p,np.uint8).reshape(720,1280,3); done=time.perf_counter(); p.unlink(); images.append(a)
    timings.append(dict(frame=i,wall_ms=(done-t)*1000,render_ms=float((ipc/f'{k}.seconds').read_text())*1000,dispatch_late_ms=(t-target)*1000 if target is not None else None,completion_late_ms=(done-target)*1000 if target is not None else None))
   proc.stdin.write('-1\n');proc.stdin.flush(); assert proc.wait(timeout=60)==0
 finally:
  if proc is not None and proc.poll() is None: proc.kill();proc.wait()
 for k in save: Image.fromarray(images[k]).save(out/'images'/f'{tag}_{k}.png')
 warnings=re.findall(r'\[instance=(\d+), primitive @ (\d+)\] missing required attributes \(([^)]+)\), declared=([^\s]+)',log.read_text(errors='replace'))
 return images,timings,dict(dither=re.findall(r"S2S_DITHER_EFFECTIVE=(\d+) TAA=(\d+)",log.read_text()),uv_meshes=sorted(set(re.findall(r"S2S_UV_FALLBACK=([^\s]+)",log.read_text()))),count=len(warnings),instances=sorted(set(int(w[0]) for w in warnings)),masks=sorted(set((w[2],w[3]) for w in warnings)))

config=json.loads(Path(__file__).with_name('targets.json').read_text()); targets=set(config['meshes'])
for r in inventory:
 if r['mesh'] in targets:
  assert r['texcoord_count']==0 and r['mat_texid'] is not None and all(x<0 for x in r['mat_texid']), r
assert targets=={r['mesh'] for r in inventory if r['mesh'] in targets}
# Independent original executable control; candidate A must be checked against it.
ref,_,refw=run('original',xml,[0,0,25,0,50,0,99,0],save=[0,1,2,4,6])
seq=[0]*32+[25,0,50,0,99,0]+[0]*10
results={}; fresh_cases={}
for tag,d,u in [('A',0,0),('B',1,0),('C',0,1),('D',1,1)]:
 kw=dict(executable=os.environ['CANDIDATE'],dither=d,uv=u)
 a,t,w=run(tag+'_history',xml,seq,save=[0,1,31,32,34,36,47],**kw)
 fresh={}
 for i in sorted(set(seq)):
  b,_,_=run(f'{tag}_fresh_{i}',xml,[i],save=[0],**kw); fresh[i]=b[0]
 fresh_cases[tag]=fresh
 comparisons=[dict(position=k,frame=i,vs_fresh=diff(a[k],fresh[i]),vs_first_same=diff(a[k],a[0]) if i==0 else None) for k,i in enumerate(seq)]
 p,t2,w2=run(tag+'_paced',xml,[0]*5+list(range(100)),paced=True,save=[5,30,55,104],**kw)
 q=t2[5:]; wall=[x['wall_ms'] for x in q]; completion=[x['completion_late_ms'] for x in q]
 summary=dict(history_exact=sum(x['vs_fresh']['exact'] for x in comparisons),history_frames=len(seq),mean_mae=float(np.mean([x['vs_fresh']['mae'] for x in comparisons])),max_channel_error=max(x['vs_fresh']['max'] for x in comparisons),warnings=w,expected_uv_count=len(targets) if u else 0,deadline_misses=sum(x>100 for x in completion),mean_wall_ms=float(np.mean(wall)),p95_wall_ms=float(np.percentile(wall,95)),max_completion_ms=max(completion),paced_warnings=w2,original_first=diff(a[0],ref[0]),original_sequence=[diff(a[k],ref[j]) for j,k in enumerate([0,1,32,33,34,35,36,37])])
 results[tag]=summary
 (out/f'{tag}.json').write_text(json.dumps(dict(summary=summary,comparisons=comparisons,paced_timing=t2),indent=2)); print(tag,summary,flush=True); del a,p
cross={f'{a}_{b}':{str(i):diff(fresh_cases[a][i],fresh_cases[b][i]) for i in fresh_cases[a]} for a,b in [('A','B'),('A','C'),('B','D'),('C','D')]}
(out/'summary.json').write_text(json.dumps(dict(cases=results,original_warnings=refw,cross_case_fresh=cross),indent=2))
