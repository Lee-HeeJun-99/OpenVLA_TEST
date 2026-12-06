import os,re
from pathlib import Path
roots=[Path(os.environ['ISAAC_A0509_ROOT'])/'app',Path(os.environ['WORK_DIR']).parents[1]]
pat=re.compile(r'left_camera|right_camera|image_primary|camera_key|camera_name|camera_role|primary_camera|secondary_camera|pixel_values|vla.*(?:image|camera)|(?:image|camera).*vla',re.I)
seen=set(); total=0
for root in roots:
 for base,dirs,files in os.walk(root):
  dirs[:]=[d for d in dirs if d not in {'.git','.venv','venv','__pycache__','assets','reports','data','outputs','checkpoints','models','node_modules','sim-to-sim'} and not d.startswith('.')]
  for name in files:
   p=Path(base)/name
   if p.suffix not in {'.py','.yaml','.yml','.sh'} or p in seen or p.stat().st_size>500000: continue
   seen.add(p)
   lines=p.read_text(errors='replace').splitlines(); hits=[i for i,l in enumerate(lines) if pat.search(l)]
   if not hits: continue
   print('\nFILE',p)
   for i in sorted({j for h in hits for j in range(max(0,h-2),min(len(lines),h+3))}):
    print(f'{i+1}: {lines[i]}'); total+=1
    if total>=2500: print('TRUNCATED'); raise SystemExit
