import os,sys,json,tarfile
from pathlib import Path
out=Path(os.environ['OUT']); poses=('red_pregrasp','yellow_pregrasp','blue_pregrasp')
with tarfile.open(sys.argv[1]) as t:
 def read(n): return t.extractfile('./'+n).read()
 def copy(n,d):
  p=out/d; p.parent.mkdir(parents=True,exist_ok=True); p.write_bytes(read(n))
 assert read('exit_code.txt').strip()==b'0'
 for n in ('requested.json','fresh_capture.json','paired_light_summary.json'):
  copy(n,'prior_'+n if n!='requested.json' else n)
 for pose in poses:
  for case in ('base','direct_off','dome_off','base_repeat'):
   for f in (case+'_HdrColor.npz',case+'_LdrColor.npz','mj_'+case+'.npz','mj_'+case+'.png'):
    copy('fresh/'+pose+'/'+f,'prior/'+pose+'/'+f)
