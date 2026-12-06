import sys,tarfile,json
from pathlib import Path
p,i=map(Path,sys.argv[1:]);
with tarfile.open(str(p)+'.tar.gz','w:gz') as t:
 t.add(p,arcname='reports')
 for f in p.glob('*/*/comparison.json'):
  r=json.loads(f.read_text()); selected={}
  for x in r['frames']:selected[(x['phase'],x['camera'])]=x
  for x in selected.values():
   stem=f"{x['index']+1:05d}_{x['camera']}"
   for suffix in ('reference','dynamic'):
    q=i/f.parent.relative_to(p)/'images'/f'{stem}_{suffix}.png'
    if q.is_file():t.add(q,arcname=str(Path('images')/q.relative_to(i)))
 for q in (i/'blue_native'/'mujoco').glob('*.png'):t.add(q,arcname=str(Path('images')/q.relative_to(i)))
