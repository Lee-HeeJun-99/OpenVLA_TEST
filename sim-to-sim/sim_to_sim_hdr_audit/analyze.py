import os,json
from pathlib import Path
import numpy as np
from PIL import Image,ImageDraw
from common import *
o=Path(os.environ['OUT']); rows={}; missing=[]; sheet=Image.new('RGB',(900, len(CASES)*160),'#252525'); draw=ImageDraw.Draw(sheet)
for k,c in enumerate(CASES):
 n=c['name']; rows[n]={}
 for j,engine in enumerate(('isaac','mj')):
  p=o/f'{engine}_{n}.png'
  if not p.exists():
   if not (engine=='mj' and c.get('isaac_only')): missing.append(p.name)
   continue
  a=np.array(Image.open(p).convert('RGB')); assert a.shape==(HEIGHT,WIDTH,3); y=a@np.array([.2126,.7152,.0722]); vals=[]
  for x in XS:
   u=round(WIDTH/2+FOCAL*x/Z); v=HEIGHT//2; roi=a[v-12:v+13,u-12:u+13]; vals.append(dict(rgb=roi.mean((0,1)).tolist(),luma=float((roi@np.array([.2126,.7152,.0722])).mean()),std=float((roi@np.array([.2126,.7152,.0722])).std()),clip_fraction=float((roi==255).any(2).mean())))
  rows[n][engine]=vals; im=Image.open(p); im.thumbnail((440,135)); sheet.paste(im,(j*450,k*160+22)); draw.text((j*450+5,k*160+3),f'{engine}: {n}',fill='white')
(o/'panel_metrics.json').write_text(json.dumps(dict(cases=rows,missing=missing,dark_control={e: max(x['luma'] for x in rows['dark_linear'][e])<=2 for e in rows['dark_linear']},note='Encoded RGB response only; emissive units not established; not radiometric calibration.'),indent=2)); sheet.save(o/'comparison.png'); assert not missing,missing
