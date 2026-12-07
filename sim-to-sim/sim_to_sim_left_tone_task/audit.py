import sys, os, json, hashlib, subprocess, re, copy
import xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
from PIL import Image
ref,out=map(Path,sys.argv[1:]); binary=os.environ['RENDER']
assert (ref/'exit_code.txt').read_text().strip()=='0'
manifest=json.loads((ref/'fresh_capture.json').read_text()); assert len(manifest)==9
th=json.loads((ref/'previous_prephysics_summary.json').read_text())['thresholds']
rows=[]; lum=np.array([.2126,.7152,.0722]); sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
def render(xml,cam,dest,ex,cg):
 env=dict(os.environ,S2S_CAMERA_SOURCE_EXPOSURE=str(ex),S2S_CG_FIX=str(cg)); env.pop('S2S_FLOAT_TARGET',None)
 log=Path(str(dest)+'.log')
 with log.open('w') as f: subprocess.run([binary,str(xml),str(dest),'--backend=filament','--camera='+cam,'--width=1280','--height=720','--key=home','--steps=0','--geomgroup=111000'],env=env,stdout=f,stderr=subprocess.STDOUT,check=True,timeout=180)
 s=log.read_text(errors='replace'); assert 'S2S_DITHER_EFFECTIVE=0 TAA=0' in s and 'missing required attributes' not in s
 assert re.search(r'S2S_CG .*use_new='+str(cg)+r'\b',s), 'CG effect not logged'
 camera=re.findall(r'S2S_CAMERA aperture=([^\s]+) shutter=([^\s]+) iso=([^\s]+)',s); assert camera
 if ex: assert all(np.allclose(list(map(float,c)),[5,.02,100]) for c in camera)
 assert dest.is_file() and dest.read_bytes()[:8]==b'\x89PNG\r\n\x1a\n', 'Expected PNG output'
 return camera

variants=['baseline','linear','aces']; cam='left_Camera'
for e in manifest:
 assert e['physics_ticks']==0
 name=e['task']+'_'+e['phase']; folder=ref/'fresh'/name; xml=folder/'state.xml'; original_sha=sha(xml)
 v=e['views'][cam]; a=np.asarray(Image.open(ref/v['image']).convert('RGB')); assert hashlib.sha256(a.tobytes()).hexdigest()==v['sha256']
 old=np.asarray(Image.open(folder/(cam+'_mj.png')).convert('RGB')); assert a.shape==old.shape==(720,1280,3)
 af=a.astype(np.float64)/255; al=float((af@lum).mean()); case=out/name; case.mkdir()
 tree=ET.parse(xml); custom=tree.find('custom'); assert custom is not None and not list(custom), 'Unexpected custom settings'
 for label in variants:
  t=copy.deepcopy(tree); c=t.find('custom'); x=xml
  if label!='baseline':
   ET.SubElement(c,'text',name='filament.cg.tone_mapping',data=label)
   check=copy.deepcopy(t); cc=check.find('custom'); cc.remove(cc[0]); assert ET.tostring(check.getroot())==ET.tostring(tree.getroot())
   x=case/(label+'.xml'); t.write(x,encoding='utf-8')
  dest=case/(label+'.png'); render(x,cam,dest,1,1)
  b=np.asarray(Image.open(dest).convert('RGB')); assert b.shape==a.shape
  if label=='baseline': assert np.array_equal(b,old),'Baseline RGB mismatch'
  bf=b.astype(np.float64)/255; bl=float((bf@lum).mean()); mae=float(np.abs(af-bf).mean()); rel=(bl-al)/max(al,1e-9)
  rec=dict(pose=name,variant=label,rgb_mae=mae,relative_luma_error=rel,rgb_threshold_met=bool(mae<=th['diagnostic_rgb_mae'] and abs(rel)<=th['diagnostic_rgb_relative_luma']),delta_from_baseline=float(np.abs(b.astype(float)-old).mean()/255),changed_pixels=int(np.any(b!=old,axis=2).sum()),image_sha256=sha(dest),mean_rgb=bf.mean(axis=(0,1)).tolist())
  rows.append(rec); (out/'rows.json').write_text(json.dumps(rows,indent=2,allow_nan=False)); print(rec,flush=True)
 assert sha(xml)==original_sha
assert len(rows)==27
summary={}
for k in variants:
 r=[x for x in rows if x['variant']==k]; summary[k]=dict(n=len(r),mean_mae=float(np.mean([x['rgb_mae'] for x in r])),max_mae=max(x['rgb_mae'] for x in r),mean_abs_luma_error=float(np.mean([abs(x['relative_luma_error']) for x in r])),threshold_count=sum(x['rgb_threshold_met'] for x in r),unchanged_images=sum(x['changed_pixels']==0 for x in r))
(out/'summary.json').write_text(json.dumps(dict(scope='left RGB only, fixed archived poses, tone setting only',variants=summary,approved_for_physics_alignment=False,physical_hdr_equivalence=False,final_tone_selected=False),indent=2))
