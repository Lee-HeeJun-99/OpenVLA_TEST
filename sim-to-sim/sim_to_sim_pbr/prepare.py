import os, json, hashlib, copy, xml.etree.ElementTree as ET
from pathlib import Path
import mujoco as mj
import numpy as np
out=Path(os.environ['OUT']); source=Path(os.environ['SOURCE']); snap=Path(os.environ['SNAPSHOTS'])
root=ET.parse(source).getroot(); m=mj.MjModel.from_xml_path(str(source)); d=mj.MjData(m)
assert mj.__version__=='3.15.0', mj.__version__
r=json.loads(snap.read_text()); s=next(x for x in r['snapshots'] if x['phase']=='approach')
def ident(kind,name):
 i=mj.mj_name2id(m,kind,name); assert i>=0,name; return i
J=mj.mjtObj.mjOBJ_JOINT
for name,q in zip(r['names'],s['qpos']): d.qpos[m.jnt_qposadr[ident(J,name)]]=q
for name,(p,q) in s['objects'].items():
 a=m.jnt_qposadr[ident(J,name+'_free')]; d.qpos[a:a+7]=np.r_[p,np.asarray(q)/np.linalg.norm(q)]
assert np.isfinite(d.qpos).all()
# Same fixed base as original candidate; no physics step or controller modification.
key=root.find('keyframe')
if key is None: key=ET.SubElement(root,'keyframe')
assert not any(k.get('name')=='pbr_diagnostic' for k in key)
ET.SubElement(key,'key',name='pbr_diagnostic',qpos=' '.join(format(float(x),'.17g') for x in d.qpos))
for e in root.iter():
 if 'file' in e.attrib: assert Path(e.get('file')).is_absolute(), e.attrib
cases=['baseline','intensity','roughness','metallic']; reports={}
for case in cases:
 x=copy.deepcopy(root)
 if case=='intensity':
  for light in x.iter('light'): light.set('intensity',str(float(light.get('intensity'))*.5))
 if case=='roughness':
  for mat in x.iter('material'): mat.set('roughness','0.1')
 if case=='metallic':
  for mat in x.iter('material'): mat.set('metallic','0.8')
 path=out/(case+'.xml'); ET.ElementTree(x).write(path,encoding='utf-8')
 c=mj.MjModel.from_xml_path(str(path)); k=ident(mj.mjtObj.mjOBJ_CAMERA,'left_Camera'); assert k>=0
 for name in ['body_mass','body_inertia','jnt_range','geom_friction','actuator_gainprm','actuator_biasprm','cam_pos','cam_quat','cam_fovy']:
  assert np.array_equal(getattr(c,name),getattr(m,name)),(case,name)
 reports[case]={'intensity':c.light_intensity.tolist(),'roughness':c.mat_roughness.tolist(),'metallic':c.mat_metallic.tolist(),'sha256':hashlib.sha256(path.read_bytes()).hexdigest()}
(out/'inputs.json').write_text(json.dumps({'source':str(source),'source_sha256':hashlib.sha256(source.read_bytes()).hexdigest(),'version':mj.__version__,'qpos':d.qpos.tolist(),'physics_steps':0,'cases':reports},indent=2))
