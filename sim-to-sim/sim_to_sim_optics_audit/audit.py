import os,copy,json,subprocess,hashlib,xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
import mujoco as mj
from PIL import Image
out=Path(os.environ['OUT']); model=Path(os.environ['MODEL']); root=ET.parse(model).getroot(); m=mj.MjModel.from_xml_path(str(model)); assert mj.__version__=='3.15.0'
# no physics; all cases use the identical home keyframe.
assert mj.mj_name2id(m,mj.mjtObj.mjOBJ_KEY,'home')>=0
fields=['body_mass','body_inertia','body_ipos','body_iquat','jnt_range','geom_friction','actuator_gainprm','actuator_biasprm','cam_pos','cam_quat','cam_fovy','key_qpos','key_ctrl','geom_pos','geom_quat','geom_size','geom_rgba','mat_rgba','mat_roughness','mat_metallic']
cases=[('reference',0,0,0,None,'both'),('control',0,0,0,None,'both'),('old_plus4',0,0,4,None,'both'),('old_minus4',0,0,-4,None,'both'),('fixed_zero',1,0,0,None,'both'),('fixed_plus4',1,0,4,None,'both'),('fixed_minus4',1,0,-4,None,'both'),('source_camera',0,1,0,None,'both'),('source_camera_fixed',1,1,0,None,'both'),('source_camera_linear',1,1,0,'linear','both'),('source_camera_aces',1,1,0,'aces','both'),('source_camera_key_only',1,1,0,None,'key'),('source_camera_dome_only',1,1,0,None,'dome'),('source_camera_no_lights',1,1,0,None,'none')]
summary={}; images={}
for name,fix,cam,ev,tone,lights in cases:
 x=copy.deepcopy(root); custom=x.find('custom')
 if custom is None: custom=ET.SubElement(x,'custom')
 for el in list(custom):
  if el.get('name') in ('filament.cg.exposure','filament.cg.tone_mapping') and (ev!=0 or (el.get('name')=='filament.cg.tone_mapping' and tone)): custom.remove(el)
 if ev: ET.SubElement(custom,'numeric',name='filament.cg.exposure',data=str(ev))
 if tone: ET.SubElement(custom,'text',name='filament.cg.tone_mapping',data=tone)
 if lights!='both':
  for el in x.findall('.//light'):
   if (el.get('type')=='image' and lights not in ('dome',)) or (el.get('type')!='image' and lights not in ('key',)): el.set('intensity','0')
 p=out/f'{name}.xml'; ET.ElementTree(x).write(p,encoding='utf-8'); c=mj.MjModel.from_xml_path(str(p))
 for f in fields: assert np.array_equal(getattr(c,f),getattr(m,f)),(name,f)
 binary=os.environ['REFERENCE'] if name=='reference' else os.environ['CANDIDATE']; png=out/f'{name}.png'
 env=dict(os.environ,S2S_DITHER_OFF='1',S2S_UV_FALLBACK='1',S2S_CG_FIX=str(fix),S2S_CAMERA_SOURCE_EXPOSURE=str(cam)); env.pop('S2S_PERSIST_DIR',None)
 with (out/f'{name}.log').open('w') as log:
  r=subprocess.run([binary,str(p),str(png),'--backend=filament','--camera=left_Camera','--width=1280','--height=720','--key=home','--steps=0','--geomgroup=111000'],env=env,stdout=log,stderr=subprocess.STDOUT,timeout=180)
 if r.returncode or not png.exists(): summary[name]={'exit':r.returncode,'status':'FAIL'}; continue
 a=np.asarray(Image.open(png).convert('RGB')); images[name]=a; y=a@np.array([.2126,.7152,.0722]); summary[name]=dict(exit=0,mean_rgb=a.mean(axis=(0,1)).tolist(),mean_luma=float(y.mean()),median_luma=float(np.median(y)),dark_fraction=float((y<16).mean()),clipped_fraction=float((a==255).any(axis=2).mean()),sha256=hashlib.sha256(a.tobytes()).hexdigest(),light_intensity=c.light_intensity.tolist(),warnings=(out/f'{name}.log').read_text(errors='replace').count('missing required attributes'))
 print(name,summary[name],flush=True)
 (out/'summary.json').write_text(json.dumps(summary,indent=2))
for a,b in [('reference','control'),('control','old_plus4'),('control','old_minus4'),('control','fixed_zero'),('fixed_zero','fixed_plus4'),('fixed_zero','fixed_minus4'),('control','source_camera'),('source_camera','source_camera_fixed')]:
 if a in images and b in images: summary[a+'__'+b]={'exact':bool(np.array_equal(images[a],images[b])),'mae_255':float(np.abs(images[a].astype(np.int16)-images[b].astype(np.int16)).mean())}
(out/'summary.json').write_text(json.dumps(summary,indent=2)); assert all(n in images for n,*_ in cases); assert summary['reference__control']['exact'], 'patched control differs from validated binary'
