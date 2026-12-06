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
variants=['baseline','headlight_off','ambient_up','table_tint','floor_tint','linear_to_srgb','shadow_off']
results={}; rows=[]
def fmt(a): return ' '.join(map(str,a))
for name in variants:
 x=copy.deepcopy(root); light=x.find('worldbody/light'); visual=x.find('visual'); asset=x.find('asset')
 if name=='headlight_off':
  h=visual.find('headlight'); h=E.SubElement(visual,'headlight') if h is None else h; h.set('active','0')
 if name=='ambient_up': light.set('ambient','.55 .55 .55'); light.set('diffuse','.65 .65 .65')
 if name=='table_tint': asset.find("material[@name='oak']").set('rgba','.75 .30 .22 1')
 if name=='floor_tint': asset.find("material[@name='turf']").set('rgba','.20 .15 .24 1')
 if name=='linear_to_srgb':
  for g in x.iter('geom'):
   if g.get('group')!='0' or 'rgba' not in g.attrib: continue
   a=np.array(list(map(float,g.get('rgba').split()))); a[:3]=np.where(a[:3]<=.0031308,12.92*a[:3],1.055*np.maximum(a[:3],0)**(1/2.4)-.055);g.set('rgba',fmt(a))
 if name=='shadow_off': light.set('castshadow','false')
 dest=out/name; dest.mkdir(); im=imgs/name; im.mkdir(); (im/'isaac').symlink_to(ri/'isaac',target_is_directory=True)
 shutil.copyfile(ref/'snapshots.json',dest/'snapshots.json'); E.ElementTree(x).write(dest/'scene.xml',encoding='unicode')
 env=dict(os.environ,CANDIDATE=str(dest/'scene.xml'),RESPONSE_DIR=str(dest),PAIR_IMAGES=str(im))
 try:
  with (dest/'run.log').open('w') as f: rc=subprocess.run([sys.executable,str(Path(__file__).with_name('replay.py'))],env=env,stdout=f,stderr=subprocess.STDOUT).returncode
 finally: (im/'isaac').unlink()
 if rc or not (dest/'replay.json').exists(): results[name]={'exit':rc,'error':'replay failed'}; continue
 r=json.loads((dest/'replay.json').read_text()); vals=[v['rgb']['mae'] for s in r['samples'] if s['capture_quality']['stable_window_pass'] for v in s['cameras'].values()]; results[name]={'exit':rc,'stable_mae':float(np.mean(vals)),'samples':len(vals),'phase_mae':{s['phase']:{k:v['rgb']['mae'] for k,v in s['cameras'].items()} for s in r['samples']}}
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
