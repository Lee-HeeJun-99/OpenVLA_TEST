import json,sys
from pathlib import Path
import numpy as np
from PIL import Image,ImageDraw
root=Path(sys.argv[1]); rows=json.loads((root/'pair_summary.json').read_text()); assert len(rows)==16 and all(r['hdr_mae'] is not None for r in rows)
variants=['baseline','constant','tint','light']; result={}
for v in variants:
 r=[x for x in rows if x['variant']==v]; assert len(r)==4
 result[v]={k:float(np.mean([x[k] for x in r])) for k in ['rgb_mae','hdr_mae','isaac_luma','mujoco_luma','aces_rgb_mae','aces_luma']}; result[v]['camera_gate']=all(x['camera_position_error_m']<=.002 and x['camera_rotation_error_deg']<=.1 for x in r)
canvas=Image.new('RGB',(5*384,2*240),'white'); draw=ImageDraw.Draw(canvas)
for i,cap in enumerate(['capture_a','capture_b']):
 for j,(label,path) in enumerate([('Isaac RGB',root/cap/'isaac_0.png')]+[(v,root/f'{cap}_{v}_post.png') for v in variants]):
  draw.text((j*384+5,i*240+2),f'{cap} / {label}',fill='black'); canvas.paste(Image.open(path).convert('RGB').resize((384,216)),(j*384,i*240+20))
canvas.save(root/'comparison.png'); (root/'recheck_summary.json').write_text(json.dumps(dict(models=result,approved_for_production=False,physical_unit_equivalence=False),indent=2)); print(json.dumps(result,indent=2)); sys.exit(0 if all(v['camera_gate'] for v in result.values()) else 2)
