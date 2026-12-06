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

# Light-off controls are diagnostic only, not candidates for alignment.
variants=['baseline','direct_off','dome_off','both_lights_off','near_dark_a','near_dark_b']
cam='left_Camera'; changes=[]
for e in manifest:
 assert e['physics_ticks']==0 and cam in e['views']
 name=e['task']+'_'+e['phase']; folder=ref/'fresh'/name; xml=folder/'state.xml'; before=sha(xml)
 v=e['views'][cam]; a=np.asarray(Image.open(ref/v['image']).convert('RGB')); assert hashlib.sha256(a.tobytes()).hexdigest()==v['sha256']
 old=np.asarray(Image.open(folder/(cam+'_mj.png')).convert('RGB')); assert a.shape==old.shape==(720,1280,3)
 af=a.astype(np.float32)/255; al=float((af@lum).mean()); case=out/name; case.mkdir(parents=True,exist_ok=True)
 tree=ET.parse(xml); lights=tree.findall('.//light'); direct=[l for l in lights if l.get('directional')=='true']; dome=[l for l in lights if l.get('type')=='image']
 assert len(lights)==2 and len(direct)==len(dome)==1 and dome[0].get('name')=='source_dome', 'Unexpected light layout; no automatic modification'
 assert float(direct[0].get('intensity'))>0 and float(dome[0].get('intensity'))>0
 base=None
 for label in variants:
  t=copy.deepcopy(tree); edits=[]
  for i,l in enumerate(t.findall('.//light')):
   is_dome=l.get('type')=='image'; disable=(label=='both_lights_off' or label=='dome_off' and is_dome or label=='direct_off' and not is_dome)
   if disable or label.startswith('near_dark_'):
    value='0' if disable else ('0.001' if label=='near_dark_a' else '0.01')
    edits.append(dict(index=i,name=l.get('name'),old=l.get('intensity'),new=value)); l.set('intensity',value)
  # All other XML fields must be identical. Revert edits in a copy and compare.
  check=copy.deepcopy(t)
  for edit in edits: check.findall('.//light')[edit['index']].set('intensity',edit['old'])
  assert ET.tostring(check.getroot())==ET.tostring(tree.getroot())
  x=case/(label+'.xml'); t.write(x,encoding='utf-8')
  # Baseline uses original archived XML exactly.
  dest=case/(label+'.png'); camera=render(xml if label=='baseline' else x,cam,dest,1,1)
  b=np.asarray(Image.open(dest).convert('RGB')); assert b.shape==a.shape
  if label=='baseline': assert np.array_equal(b,old),'Baseline RGB mismatch'; base=b.astype(np.float32)/255
  bf=b.astype(np.float32)/255; bl=float((bf@lum).mean()); mae=float(np.abs(af-bf).mean()); rel=(bl-al)/max(al,1e-9)
  rec=dict(pose=name,variant=label,effective_camera=camera,rgb_mae=mae,relative_luma_error=rel,rgb_threshold_met=bool(mae<=th['diagnostic_rgb_mae'] and abs(rel)<=th['diagnostic_rgb_relative_luma']),delta_from_baseline=float(np.abs(bf-base).mean()),mean_rgb=bf.mean(axis=(0,1)).tolist(),isaac_mean_rgb=af.mean(axis=(0,1)).tolist(),changed_pixels=int(np.any(b!=old,axis=2).sum()),image_sha256=sha(dest),edits=edits)
  rows.append(rec); (out/'left_optical_rows.json').write_text(json.dumps(rows,indent=2,allow_nan=False)); print(name,label,mae,flush=True)
 assert sha(xml)==before
 changes.append(dict(pose=name,lights=[l.attrib for l in lights],materials=[m.attrib for m in tree.findall('.//asset/material')],cube_geoms={n:[g.attrib for g in tree.findall(f'.//body[@name="{n}"]/geom')] for n in ('Cube_7cm','YellowCube','BlueCube')},custom=[el.attrib for el in tree.findall('.//custom/*')]))
 # Diagnostic images retain native RGB; contact sheet only for human review.
 sheet=Image.new('RGB',(640*3,360*3)); paths=[ref/v['image']]+[case/(k+'.png') for k in variants]
 from PIL import ImageDraw
 draw=ImageDraw.Draw(sheet)
 for i,(label,path) in enumerate(zip(['Isaac']+variants,paths)):
  xx=i%3*640; yy=i//3*360; sheet.paste(Image.open(path).convert('RGB').resize((640,360)),(xx,yy)); draw.text((xx+6,yy+6),label,fill='white',stroke_width=2,stroke_fill='black')
 sheet.save(case/'comparison.jpg',quality=90)
assert len(rows)==54
summary={}
for k in variants:
 r=[x for x in rows if x['variant']==k]; summary[k]=dict(n=len(r),mean_mae=float(np.mean([x['rgb_mae'] for x in r])),mean_delta_from_baseline=float(np.mean([x['delta_from_baseline'] for x in r])),threshold_count=sum(x['rgb_threshold_met'] for x in r),unchanged_images=sum(x['changed_pixels']==0 for x in r))
(out/'left_light_controls_summary.json').write_text(json.dumps(dict(scope='left RGB only; no depth or right camera reads; zero and positive near-dark controls; not alignment candidates',variants=summary,baseline_all_pass=summary['baseline']['threshold_count']==9,approved_for_physics_alignment=False,hdr_status='not measured',physical_light_equivalence='not established; actual light handling must be confirmed in renderer source'),indent=2))
(out/'scene_optical_inventory.json').write_text(json.dumps(changes,indent=2))
