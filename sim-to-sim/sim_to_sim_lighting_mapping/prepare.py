import os,json,copy,math,hashlib,xml.etree.ElementTree as ET
from pathlib import Path
import mujoco as mj
import numpy as np
out=Path(os.environ['OUT']); src=Path(os.environ['SOURCE']); original=Path(os.environ['ISAAC_LIGHTING']); info=json.loads(original.read_text()); root=ET.parse(src).getroot(); m=mj.MjModel.from_xml_path(str(src)); assert mj.__version__=='3.15.0'
def attr(l,k): return l['attrs']['inputs:'+k]['value']
key=next(l for l in info['lights'] if l['type']=='DistantLight'); dome=next(l for l in info['lights'] if l['type']=='DomeLight')
ki=float(attr(key,'intensity'))*2**float(attr(key,'exposure')); di=float(attr(dome,'intensity'))*2**float(attr(dome,'exposure')); tint=np.array(attr(dome,'color')); enc=np.where(tint<=.0031308,12.92*tint,1.055*tint**(1/2.4)-.055)
report={'source':str(src),'source_sha256':hashlib.sha256(src.read_bytes()).hexdigest(),'isaac_lighting':str(original),'key_source':ki,'dome_source':di,'dome_linear_rgb':tint.tolist(),'dome_srgb_encoded':enc.tolist(),'key_angle':attr(key,'angle'),'key_normalize':attr(key,'normalize'),'usd_version':key['attrs'].get('omni:rtx:usdluxVersion',{}),'usd_default':info['settings'].get('/rtx/lighting/defaultUsdLuxVersion'),'physics_steps':0,'cases':{},'limitations':['raw source intensity is not proven photometrically equivalent','texture color-space behavior unverified','angular extent and camera exposure/tone mapping unmatched']}
# Two color encodings are diagnostics, not RGB fitting. No final model promotion.
cases={'baseline':None,'white_dome':np.ones(3),'source_tint':tint,'srgb_tint':enc,'source_half':tint,'source_exp_minus4':tint,'source_exp_plus4':tint,'source_linear':tint,'source_aces':tint}
for case,color in cases.items():
 try:
  x=copy.deepcopy(root); asset=x.find('asset'); world=x.find('worldbody'); custom=x.find('custom')
  if custom is None: custom=ET.SubElement(x,'custom')
  if color is not None:
   rgb=' '.join(str(float(v)) for v in color)
   ET.SubElement(asset,'texture',name='source_dome',type='cube',builtin='flat',rgb1=rgb,rgb2=rgb,width='64',height='64')
   ET.SubElement(world,'light',name='source_dome',type='image',texture='source_dome',intensity=str(di/2 if case=='source_half' else di),diffuse='1 1 1')
   # Remove the old Classic-only ambient proxy to avoid duplicate contribution.
   for light in world.findall('light'):
    if light.get('name')!='source_dome': light.set('ambient','0 0 0')
  if 'exp_' in case: ET.SubElement(custom,'numeric',name='filament.cg.exposure',data='-4' if 'minus' in case else '4')
  if case in ('source_linear','source_aces'): ET.SubElement(custom,'text',name='filament.cg.tone_mapping',data=case.split('_')[1])
  p=out/(case+'.xml'); ET.ElementTree(x).write(p,encoding='utf-8'); c=mj.MjModel.from_xml_path(str(p))
  for n in ('body_mass','body_inertia','body_ipos','body_iquat','jnt_range','geom_friction','actuator_gainprm','actuator_biasprm','cam_pos','cam_quat','cam_fovy','key_qpos','geom_pos','geom_quat','geom_size','geom_rgba','mat_rgba','mat_roughness','mat_metallic'):
   assert np.array_equal(getattr(c,n),getattr(m,n)),n
  row={'status':'READY','light_intensity':c.light_intensity.tolist()}
  if color is not None:
   tid=mj.mj_name2id(c,mj.mjtObj.mjOBJ_TEXTURE,'source_dome'); assert tid>=0
   start=int(c.tex_adr[tid]); end=int(c.tex_adr[tid+1]) if tid+1<c.ntex else len(c.tex_data); data=np.asarray(c.tex_data[start:end]); row['texture_bytes_first_24']=data[:24].tolist(); row['requested_rgb']=color.tolist()
  report['cases'][case]=row
 except Exception as e:
  (out/(case+'.xml')).unlink(missing_ok=True); report['cases'][case]={'status':'BLOCKED','error':repr(e)}
(out/'inputs.json').write_text(json.dumps(report,indent=2))
