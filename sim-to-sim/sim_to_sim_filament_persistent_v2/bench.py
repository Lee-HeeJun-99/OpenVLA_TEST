import os,time,json,subprocess,hashlib
from pathlib import Path
import numpy as np
from PIL import Image
out=Path(os.environ['OUT']); old=Path(os.environ['PREVIOUS']); binary=os.environ['PERSIST_RENDER']; rows=json.loads((old/'frames.json').read_text()); assert len(rows)==100
ipc=out/'ipc'; ipc.mkdir(); (out/'rgb').mkdir(); results=[]
def wait(path, proc, limit):
 end=time.monotonic()+limit
 while not path.exists():
  if proc.poll() is not None: raise RuntimeError(f'render exited {proc.returncode}; see worker.log')
  if time.monotonic()>end: raise TimeoutError(str(path))
  time.sleep(.001)
 return path
cmd=[binary,str(out/'benchmark.xml'),str(out/'unused.png'),'--backend=filament','--camera=left_Camera','--width=1280','--height=720','--steps=0','--geomgroup=111000']; env=dict(os.environ,S2S_PERSIST_DIR=str(ipc)); start=time.perf_counter(); proc=None
try:
 with (out/'worker.log').open('w') as log:
  proc=subprocess.Popen(cmd,stdin=subprocess.PIPE,stdout=log,stderr=subprocess.STDOUT,text=True,env=env)
  wait(ipc/'ready',proc,180); startup=time.perf_counter()-start
  for k,r in enumerate(rows):
   assert r['frame_id']==k
   line=' '.join([str(k)]+[format(float(v),'.17g') for v in [r['time'],*r['qpos'],*r['qvel'],*r['ctrl']]])+'\n'; t=time.perf_counter(); proc.stdin.write(line);proc.stdin.flush(); f=wait(ipc/f'{k}.rgb',proc,60); a=np.fromfile(f,dtype=np.uint8).reshape(720,1280,3); wall=time.perf_counter()-t; render_s=float((ipc/f'{k}.seconds').read_text()); f.unlink()
   prev=np.asarray(Image.open(old/'rgb'/f'{k:03d}.png').convert('RGB')); delta=np.abs(a.astype(np.int16)-prev.astype(np.int16)); Image.fromarray(a).save(out/'rgb'/f'{k:03d}.png'); results.append(dict(frame_id=k,time=r['time'],wall_s=wall,render_s=render_s,mae=float(delta.mean()/255),max_diff=int(delta.max()),same=bool(np.array_equal(a,prev)),sha256=hashlib.sha256(a.tobytes()).hexdigest())); (out/'frames.json').write_text(json.dumps(results,indent=2)); print(k,round(wall*1000,2),'ms',results[-1]['mae'],flush=True)
  proc.stdin.write('-1\n');proc.stdin.flush(); assert proc.wait(timeout=60)==0
finally:
 if proc is not None and proc.poll() is None:proc.kill();proc.wait()
 w=np.array([r['wall_s'] for r in results]); steady=w[1:]; s=np.array([r['render_s'] for r in results]); report=dict(frames=len(results),startup_s=locals().get('startup'),mean_ms=float(w.mean()*1000) if len(w) else None,p95_ms=float(np.percentile(w,95)*1000) if len(w) else None,steady_p95_ms=float(np.percentile(steady,95)*1000) if len(steady) else None,render_mean_ms=float(s.mean()*1000) if len(s) else None,exact_rgb_count=sum(r['same'] for r in results),max_rgb_mae=max((r['mae'] for r in results),default=None),unique_rgb=len({r['sha256'] for r in results}),throughput_fps=float(len(w)/w.sum()) if len(w) else None,notes=['One worker, sequential snapshot requests, no physics steps.','Wall includes text IPC, forward kinematics, GPU rendering, readback and raw file transfer, not PNG encoding or VLA.','Prior offline snapshots reused; tests rendering consistency, not new dynamic response.','10Hz target requires p95 <=100ms; actual end-to-end rollout not tested.']); (out/'summary.json').write_text(json.dumps(report,indent=2)); print(json.dumps(report,indent=2))
