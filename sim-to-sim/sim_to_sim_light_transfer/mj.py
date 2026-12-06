import os,subprocess,xml.etree.ElementTree as E,json
from pathlib import Path
from common import *
import mujoco as mj
out=Path(os.environ['OUT']); env=dict(os.environ,S2S_DITHER_OFF='1',S2S_UV_FALLBACK='1',S2S_CG_FIX='1',S2S_CAMERA_SOURCE_EXPOSURE='1'); env.pop('S2S_PERSIST_DIR',None)
cases=[]
for base in CASES:
 for variant in ('encoded','hypothesis'):
  cases.append(dict(base,name=base['name']+'_'+variant,variant=variant))
for c in cases:
 if c.get("isaac_only"): continue
 if c['variant']=='hypothesis': c=dict(c,key=c['key']*KEY_SCALE,dome=c['dome']*DOME_SCALE)
 r=E.Element('mujoco',model='optical_panel'); vis=E.SubElement(r,'visual'); E.SubElement(vis,'headlight',active='0'); E.SubElement(vis,'global',offwidth=str(WIDTH),offheight=str(HEIGHT)); E.SubElement(r,'statistic',extent='1'); a=E.SubElement(r,'asset'); w=E.SubElement(r,'worldbody'); E.SubElement(w,'camera',name='panel_camera',pos=f'0 0 {Z}',quat='1 0 0 0',fovy=str(FOV)); tint=c.get('tint',False)
 # Thin closed mesh with explicit UV, identical front plane at z=0.
 obj=out/'panel.obj'; obj.write_text('v -0.16 -0.3 0\nv 0.16 -0.3 0\nv 0.16 0.3 0\nv -0.16 0.3 0\nv -0.16 -0.3 -0.01\nv 0.16 -0.3 -0.01\nv 0.16 0.3 -0.01\nv -0.16 0.3 -0.01\nvt 0 0\nvt 1 0\nvt 1 1\nvt 0 1\nf 1/1 2/2 3/3 4/4\nf 8/4 7/3 6/2 5/1\nf 5/1 6/2 2/3 1/4\nf 6/1 7/2 3/3 2/4\nf 7/1 8/2 4/3 3/4\nf 8/1 5/2 1/3 4/4\n'); E.SubElement(a,'mesh',name='panel',file=str(obj))
 # Explicit image light with black texture and positive scale avoids both fallback branches when dome=0.
 color=(DOME_COLOR if tint else (1,1,1)) if c['dome'] else (0,0,0); rgb=' '.join(map(str,color)); E.SubElement(a,'texture',name='env',type='cube',builtin='flat',rgb1=rgb,rgb2=rgb,width='64',height='64'); E.SubElement(w,'light',name='dome',type='image',texture='env',intensity=str(c['dome'] or 1)); E.SubElement(w,'light',name='key',directional='true',dir=f'{-math.sin(math.radians(c["angle"]))} 0 {-math.cos(math.radians(c["angle"]))}',pos='0 0 3',intensity=str(c['key']),diffuse=' '.join(map(str,KEY_COLOR if tint else (1,1,1))),castshadow='false')
 for i,(x,v) in enumerate(zip(XS,LEVELS)):
  v=srgb_encode(v)
  mat=E.SubElement(a,'material',name=f'm{i}',rgba=('0 0 0 1' if c.get('emission') else f'{v} {v} {v} 1'),roughness=str(c['rough']),metallic='0');
  if c.get('emission'):
   E.SubElement(a,'texture',name=f'e{i}',type='2d',builtin='flat',rgb1='1 1 1',rgb2='1 1 1',width='4',height='4'); E.SubElement(mat,'layer',texture=f'e{i}',role='emissive'); mat.set('emission',str(v))
  E.SubElement(w,'geom',name=f'p{i}',type='mesh',mesh='panel',material=f'm{i}',pos=f'{x} 0 0',contype='0',conaffinity='0')
 custom=E.SubElement(r,'custom'); E.SubElement(custom,'text',name='filament.cg.tone_mapping',data=c['tone']); E.SubElement(custom,'numeric',name='filament.cg.exposure',data='0')
 if c['variant']=='mult1': E.SubElement(custom,'numeric',name='filament.phong.emissive_multiplier',data='1')
 p=out/f'mj_{c["name"]}.xml'; E.ElementTree(r).write(p,encoding='utf-8'); m=mj.MjModel.from_xml_path(str(p)); print(c['name'],m.light_intensity.tolist(),flush=True)
 for mode in ('float','ldr'):
  ee=dict(env,S2S_SHUTTER_SECONDS=str(.02*2**c['ev']))
  ee.pop('S2S_FLOAT_TARGET',None)
  if mode=='float': ee['S2S_FLOAT_TARGET']='1'
  dest=out/f'mj_{c["name"]}.{ "raw" if mode=="float" else "png"}'
  with (out/f'mj_{c["name"]}_{mode}.log').open('w') as f:
   subprocess.run([os.environ['RENDER'],str(p),str(dest),'--backend=filament','--camera=panel_camera','--width=1280','--height=720','--steps=0'],env=ee,stdout=f,stderr=subprocess.STDOUT,check=True,timeout=180)
  if mode=='float':
   import numpy as np
   raw=np.fromfile(dest,dtype=np.float32); assert raw.size==WIDTH*HEIGHT*4,(dest,raw.size)
   np.savez_compressed(dest.with_suffix('.npz'),data=raw.reshape(HEIGHT,WIDTH,4)); dest.unlink()
