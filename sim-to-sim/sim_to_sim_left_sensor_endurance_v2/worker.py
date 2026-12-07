import os,time,subprocess
from pathlib import Path
import numpy as np
def wait(p,proc,timeout=60):
 end=time.monotonic()+timeout
 while not p.exists():
  if proc.poll() is not None: raise RuntimeError(f'worker exit {proc.returncode}: {p}')
  if time.monotonic()>end: raise TimeoutError(str(p))
  time.sleep(.001)
class Worker:
 def __init__(self,tag,output,model,renderer):
  self.xml=str(model); self.binary=str(renderer); out=Path(output); self.ipc=out/tag; self.ipc.mkdir(); self.log=out/(tag+'.log'); self.f=self.log.open('w'); self.p=None; self.k=0
 def __enter__(self):
  try:
   self.p=subprocess.Popen([self.binary,self.xml,str(self.ipc/'unused.png'),'--backend=filament','--camera=left_Camera','--width=1280','--height=720','--steps=0','--geomgroup=111000'],stdin=subprocess.PIPE,stdout=self.f,stderr=subprocess.STDOUT,text=True,env=dict(os.environ,S2S_PERSIST_DIR=str(self.ipc),S2S_DITHER_OFF='1',S2S_UV_FALLBACK='1'))
   wait(self.ipc/'ready',self.p,180); return self
  except BaseException:
   self.__exit__(*__import__('sys').exc_info()); raise
 def frame(self,r):
  k=self.k; self.k+=1; t=time.perf_counter(); self.p.stdin.write(' '.join([str(k)]+[format(float(v),'.17g') for v in [r['time'],*r['qpos'],*r['qvel'],*r['ctrl']]])+'\n'); self.p.stdin.flush(); t1=time.perf_counter(); p=self.ipc/f'{k}.rgb'; wait(p,self.p,15); t2=time.perf_counter(); a=np.fromfile(p,np.uint8).reshape(720,1280,3); p.unlink(); t3=time.perf_counter(); s=self.ipc/f'{k}.seconds'; wait(s,self.p); gpu=float(s.read_text())*1000; t4=time.perf_counter(); self.last_profile=dict(send_ms=(t1-t)*1000,wait_rgb_ms=(t2-t1)*1000,read_rgb_ms=(t3-t2)*1000,wait_seconds_ms=(t4-t3)*1000); return a,(t4-t)*1000,gpu
 def __exit__(self,typ,val,tb):
  try:
   if self.p is not None and self.p.poll() is None:
    if typ is None:
     self.p.stdin.write('-1\n'); self.p.stdin.flush(); assert self.p.wait(timeout=60)==0
    else: self.p.kill(); self.p.wait()
  finally:
   if self.p is not None and self.p.poll() is None: self.p.kill(); self.p.wait()
   self.f.close()
