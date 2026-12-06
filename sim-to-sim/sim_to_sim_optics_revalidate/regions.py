import json,sys
from pathlib import Path
import numpy as np
from PIL import Image,ImageDraw
r=Path(sys.argv[1]); w=np.array([.2126,.7152,.0722]); rows=[]
# Fixed rectangular interior patches selected from the archived reference p2_f2.
# Not segmentation masks; no table or cube visible in this pose.
regions={'background':(100,30,1100,100),'floor':(100,230,600,450),'gripper_black':(750,675,805,700),'gripper_gray':(830,610,880,630),'gripper_blue':(728,437,735,457)}
for cap in ['capture_a','capture_b']:
 a=np.asarray(Image.open(r/cap/'isaac_0.png').convert('RGB'),dtype=float)/255
 h=np.load(r/cap/'isaac_0_hdr.npz')['data'][:,:,:3].astype(float)
 for v in ['baseline','constant','tint','light']:
  for phase in ['pre','post']:
   s=r/f'{cap}_{v}_{phase}'; m=np.load(s.with_suffix('.npz'))['data'][:,:,:3].astype(float)
   for tone,path in [('default',s.with_suffix('.png')),('aces',Path(str(s)+'_aces.png'))]:
    b=np.asarray(Image.open(path).convert('RGB'),dtype=float)/255
    for name,(x,y,X,Y) in regions.items():
     q=np.s_[y:Y,x:X]; aa,bb,hh,mm=a[q],b[q],h[q],m[q]
     rows.append(dict(capture=cap,variant=v,phase=phase,tone=tone,region=name,xyxy=[x,y,X,Y],rgb_mae=float(abs(aa-bb).mean()),hdr_mae=float(abs(hh-mm).mean()),isaac_luma=float((aa@w).mean()),mujoco_luma=float((bb@w).mean()),isaac_hdr_mean=float(hh.mean()),mujoco_hdr_mean=float(mm.mean())))
 im=Image.open(r/cap/'isaac_0.png').convert('RGB'); d=ImageDraw.Draw(im)
 for name,rect in regions.items(): d.rectangle(rect,outline='yellow',width=2); d.text((rect[0],rect[1]-12),name,fill='yellow')
 im.save(r/f'{cap}_regions.png')
(r/'region_metrics.json').write_text(json.dumps(dict(method='fixed ROI, not segmentation; no table/cube visible; no production approval',rows=rows),indent=2))
