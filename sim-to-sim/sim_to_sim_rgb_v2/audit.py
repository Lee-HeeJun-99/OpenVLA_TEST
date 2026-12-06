import os,json,sys,subprocess,copy,shutil
from pathlib import Path
import xml.etree.ElementTree as E
import numpy as np
from PIL import Image,ImageDraw
src=Path(os.environ['CANDIDATE']); out=Path(os.environ['RGB_OUT']); imgs=Path(os.environ['RGB_IMAGES']); ref=Path(os.environ['SOURCE_REPORT']); ri=Path(os.environ['SOURCE_IMAGES'])
sn=json.loads((ref/'snapshots.json').read_text()); assert len(sn['snapshots'])==5
root=E.parse(src).getroot()
# Absolute asset paths; source XML is never overwritten.
for el in root.find('asset'):
 if 'file' in el.attrib:
  p=Path(el.get('file')); el.set('file',str(p if p.is_absolute() else src.parent/p))
variants=['baseline','ambient_up','material_inherit','geom_tint','oak_texture','turf_texture','both_textures','both_shadow_off']
results={}; rows=[]
def fmt(a): return ' '.join(map(str,a))
for name in variants:
 x=copy.deepcopy(root); light=x.find('worldbody/light'); visual=x.find('visual'); asset=x.find('asset')
 dest=out/name; dest.mkdir(); im=imgs/name; im.mkdir(); (im/'isaac').symlink_to(ri/'isaac',target_is_directory=True)
 if name!='baseline':
  light.set('ambient','.55 .55 .55'); light.set('diffuse','.65 .65 .65')
 if name=='material_inherit':
  for g in x.iter('geom'):
   if g.get('material') in ('oak','turf'): g.attrib.pop('rgba',None)
 if name=='geom_tint':
  for g in x.iter('geom'):
   if g.get('material')=='oak': g.set('rgba','1 .65 .55 1')
   if g.get('material')=='turf': g.set('rgba','.65 .75 .65 1')
 def texture(name, factors):
  t=asset.find(f"texture[@name='{name}']"); source=Path(t.get('file'))
  rgb=np.asarray(Image.open(source).convert('RGB'),dtype=np.float32)
  changed=np.rint(np.clip(rgb*np.asarray(factors),0,255)).astype(np.uint8)
  f=dest/(name+'_tinted.png'); Image.fromarray(changed).save(f);t.set('file',str(f))
  return {'source':str(source),'factors':factors,'mean_before':rgb.mean(axis=(0,1)).tolist(),'mean_after':changed.mean(axis=(0,1)).tolist()}
 texture_info={}
 if name in ('oak_texture','both_textures','both_shadow_off'): texture_info['oak']=texture('oak',[.85,.60,.53])
 if name in ('turf_texture','both_textures','both_shadow_off'): texture_info['turf']=texture('turf',[.70,.65,.85])
 if name=='both_shadow_off': light.set('castshadow','false')
 (dest/'texture_info.json').write_text(json.dumps(texture_info,indent=2))
 shutil.copyfile(ref/'snapshots.json',dest/'snapshots.json'); E.ElementTree(x).write(dest/'scene.xml',encoding='unicode')
 env=dict(os.environ,CANDIDATE=str(dest/'scene.xml'),RESPONSE_DIR=str(dest),PAIR_IMAGES=str(im))
 try:
  with (dest/'run.log').open('w') as f: rc=subprocess.run([sys.executable,str(Path(__file__).with_name('replay.py'))],env=env,stdout=f,stderr=subprocess.STDOUT).returncode
 finally: (im/'isaac').unlink()
 if rc or not (dest/'replay.json').exists(): results[name]={'exit':rc,'error':'replay failed'}; continue
 r=json.loads((dest/'replay.json').read_text()); vals=[v['rgb']['mae'] for s in r['samples'] if s['capture_quality']['stable_window_pass'] for v in s['cameras'].values()]; results[name]={'exit':rc,'stable_mae':float(np.mean(vals)),'samples':len(vals),'phase_mae':{s['phase']:{k:v['rgb']['mae'] for k,v in s['cameras'].items()} for s in r['samples']}}
 # Compare against the actual ambient-up render, including all channels.
 if name not in ('baseline','ambient_up'):
  delta=[]; exact=[]
  for s in sn['snapshots']:
   for path in s['images'].values():
    aa=np.asarray(Image.open(imgs/'ambient_up'/'mujoco'/path).convert('RGB'),dtype=np.int16); bb=np.asarray(Image.open(im/'mujoco'/path).convert('RGB'),dtype=np.int16)
    delta.append(float(np.abs(aa-bb).mean()/255)); exact.append(float(np.mean(np.all(aa==bb,axis=2))))
  results[name]['render_change_vs_ambient_mae']=float(np.mean(delta));results[name]['exact_pixel_fraction_vs_ambient']=float(np.mean(exact))
 results[name]['calibration_mae']=float(np.mean([v['rgb']['mae'] for s in r['samples'] if s['capture_quality']['stable_window_pass'] and s['phase']!='lift' for v in s['cameras'].values()]))
 results[name]['lift_check_mae']=float(np.mean([v['rgb']['mae'] for s in r['samples'] if s['phase']=='lift' for v in s['cameras'].values()]))
 rows.append(name)
 (out/'summary.json').write_text(json.dumps(results,indent=2))
# Compact visual comparison, all raw renders retained separately.
for cam in ['left','right']:
 sheet=Image.new('RGB',(240*(len(rows)+1),155*5),'white'); draw=ImageDraw.Draw(sheet)
 for i,s in enumerate(sn['snapshots']):
  p=s['images'][cam+'_Camera']
  for j,n in enumerate(['isaac']+rows):
   f=ri/'isaac'/p if n=='isaac' else imgs/n/'mujoco'/p
   a=Image.open(f).convert('RGB'); a.thumbnail((240,135));sheet.paste(a,(j*240,i*155+20));draw.text((j*240+2,i*155+2),s['phase']+' '+n,fill='black')
 sheet.save(out/(cam+'_comparison.jpg'))
assert 'baseline' in results and results['baseline'].get('samples')==8
assert len(rows)==len(variants),results
