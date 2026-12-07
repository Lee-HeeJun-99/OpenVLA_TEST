import os,json,subprocess,math
from pathlib import Path
import xml.etree.ElementTree as E
import mujoco as mj
from common import POINTS,CASES,K_REF,HALF_PX
out=Path(os.environ['OUT']); rows=[]
for name,d in list(CASES.items())+[('baseline_repeat',None)]:
    root=E.Element('mujoco',model='projection_diagnostic');E.SubElement(root,'statistic',extent='1');v=E.SubElement(root,'visual');E.SubElement(v,'global',offwidth='1280',offheight='720');E.SubElement(v,'map',znear='.05',zfar='100');E.SubElement(v,'headlight',active='0');a=E.SubElement(root,'asset');E.SubElement(a,'material',name='marker',rgba='1 0 1 1',emission='1');w=E.SubElement(root,'worldbody');E.SubElement(w,'camera',name='left_Camera',pos='0 0 0',quat='1 0 0 0',fovy=str(math.degrees(2*math.atan(360/K_REF))));E.SubElement(w,'light',name='direct',directional='true',dir='0 0 -1',intensity='1985');
    if d is not None:
        for i,(u,v) in enumerate(POINTS):
            x=(u-640)*d/K_REF;y=-(v-360)*d/K_REF;h=HALF_PX*d/K_REF
            E.SubElement(w,'geom',name=f'm{i}',type='box',pos=f'{x} {y} {-d}',size=f'{h} {h} {d*.0001}',material='marker',contype='0',conaffinity='0')
    E.SubElement(E.SubElement(root,'keyframe'),'key',name='home');p=out/f'mj_{name}.xml';E.ElementTree(root).write(p,encoding='unicode');m=mj.MjModel.from_xml_path(str(p));assert abs(m.stat.extent-1)<1e-8
    dest=out/f'mj_{name}.png'
    with (out/f'mj_{name}.log').open('w') as f:subprocess.run([os.environ['RENDER'],str(p),str(dest),'--backend=filament','--camera=left_Camera','--width=1280','--height=720','--key=home','--steps=0','--geomgroup=111000'],stdout=f,stderr=subprocess.STDOUT,check=True,timeout=180)
    rows.append(dict(case=name,near=float(m.vis.map.znear*m.stat.extent),far=float(m.vis.map.zfar*m.stat.extent),fovy=float(m.cam_fovy[0])))
    (out/'mj_projection.json').write_text(json.dumps(rows,indent=2))
