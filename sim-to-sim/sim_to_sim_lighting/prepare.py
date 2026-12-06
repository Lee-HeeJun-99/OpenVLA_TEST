import os,json,copy,xml.etree.ElementTree as ET,hashlib
from pathlib import Path
import mujoco as mj
import numpy as np
out=Path(os.environ['OUT']); src=Path(os.environ['SOURCE']); root=ET.parse(src).getroot(); m=mj.MjModel.from_xml_path(str(src))
assert mj.__version__=='3.15.0'
report={'source':str(src),'sha256':hashlib.sha256(src.read_bytes()).hexdigest(),'cases':{},'physics_steps':0}
for case in ('baseline','dome_probe','dome_half','exposure_probe','linear_probe'):
 try:
  x=copy.deepcopy(root); asset=x.find('asset'); world=x.find('worldbody'); custom=x.find('custom')
  if custom is None: custom=ET.SubElement(x,'custom')
  if case.startswith('dome'):
   # Uniform white environment with authored source tint in diffuse. Diagnostic only: actual radiometric conversion and tint handling are not established.
   ET.SubElement(asset,'texture',name='diagnostic_dome',type='cube',builtin='flat',rgb1='1 1 1',rgb2='1 1 1',width='64',height='64')
   ET.SubElement(world,'light',name='diagnostic_dome',type='image',texture='diagnostic_dome',intensity='555' if case=='dome_probe' else '277.5',diffuse='0.82 0.88 1')
  if case=='exposure_probe': ET.SubElement(custom,'numeric',name='filament.cg.exposure',data='1')
  if case=='linear_probe': ET.SubElement(custom,'text',name='filament.cg.tone_mapping',data='linear')
  p=out/(case+'.xml'); ET.ElementTree(x).write(p,encoding='utf-8'); c=mj.MjModel.from_xml_path(str(p))
  for n in ('body_mass','body_inertia','jnt_range','geom_friction','actuator_gainprm','actuator_biasprm','cam_pos','cam_quat','cam_fovy','key_qpos','geom_pos','geom_quat','geom_size'):
   assert np.array_equal(getattr(c,n),getattr(m,n)),n
  report['cases'][case]={'status':'READY','light_intensity':c.light_intensity.tolist(),'light_type':c.light_type.tolist()}
 except Exception as e: report['cases'][case]={'status':'BLOCKED','error':repr(e)}
(out/'inputs.json').write_text(json.dumps(report,indent=2))
