"""Re-use SHA-verified stable states. Single-factor raw/encoded material diagnostics.
No pixel fitting, no light changes, no state alignment by image, no automatic selection.
"""
import os,json,hashlib,copy,math,traceback,xml.etree.ElementTree as E
from pathlib import Path
import numpy as np
from PIL import Image,ImageDraw
import mujoco as mj
import pair_poses as pp
root=Path(os.environ['OUT']); ref=Path(os.environ['REF']); baseline=Path(os.environ['MODEL']); out=root/'optical'; out.mkdir(exist_ok=True)
read=lambda p:json.loads(Path(p).read_text()); sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
assert sha(root/'tint.xml')=='2aa6f4798cb28e46c8da37a8ac8385d737134ae582bcbb43a8918117a7ec426b'
assert sha(ref/'tint.xml')==sha(root/'tint.xml')
orig=E.parse(baseline).getroot(); tint=E.parse(root/'tint.xml').getroot()
assert len(list(orig.iter()))==len(list(tint.iter()))
parent={y:x for x in tint.iter() for y in x}; changed=[]
for a,b in zip(orig.iter(),tint.iter()):
 assert a.tag==b.tag and set(a.attrib)==set(b.attrib)
 for k,v in a.attrib.items():
  if b.get(k)==v: continue
  assert k=='rgba' and a.tag in ('material','geom')
  name=b.get('name',''); par=parent.get(b); pname=par.get('name','') if par is not None else ''
  group=('robot' if name.startswith('source_robot_') else 'table' if name in ('oak','source_uv_Top') else 'floor' if name in ('turf','source_uv_floor') else 'cube' if pname in ('Cube_7cm','YellowCube','BlueCube') else 'legs' if name.startswith('Leg') else None)
  assert group,(a.tag,name,pname); changed.append((group,name,pname,v,b.get(k)))
assert len(changed)==47,len(changed)
variants={'tint':None,'table_raw':'table','floor_raw':'floor','cube_raw':'cube','robot_raw':'robot','tint_aces':None}
model_paths={}; audit={}
# Only a single class of material values is reverted to source numeric encoding in each diagnostic.
for name,group in variants.items():
 t=copy.deepcopy(tint); parents={y:x for x in t.iter() for y in x}; changes=[]
 for a,b in zip(orig.iter(),t.iter()):
  if not group or a.get('rgba')==b.get('rgba'): continue
  n=b.get('name',''); p=parents.get(b); pn=p.get('name','') if p is not None else ''
  for g,cn,cp,v,enc in changed:
   if (g,cn,cp)==(group,n,pn) and b.get('rgba')==enc and a.get('rgba')==v:
    b.set('rgba',v); changes.append(dict(group=g,element=n,parent=pn,encoded=enc,raw=v)); break
 if group: assert len(changes)==sum(x[0]==group for x in changed),(name,len(changes))
 if name=='tint_aces':
  c=t.find('custom'); assert c is not None and c.find('text[@name="filament.cg.tone_mapping"]') is None
  E.SubElement(c,'text',name='filament.cg.tone_mapping',data='aces'); changes.append(dict(field='filament.cg.tone_mapping',value='aces'))
 dest=out/(name+'.xml'); E.ElementTree(t).write(dest,encoding='utf-8'); model_paths[name]=dest
 mm=mj.MjModel.from_xml_path(str(dest)); refm=pp.m
 for f in ('body_mass','body_inertia','body_ipos','body_iquat','geom_size','geom_pos','geom_quat','geom_friction','geom_contype','geom_conaffinity','jnt_pos','jnt_axis','jnt_range','dof_damping','dof_armature','actuator_gainprm','actuator_biasprm','key_qpos','key_qvel','key_ctrl','cam_pos','cam_quat','cam_fovy','mesh_vert','mesh_face'):
  assert np.array_equal(getattr(mm,f),getattr(refm,f)),(name,f)
 assert mm.opt.timestep==refm.opt.timestep and np.array_equal(mm.opt.gravity,refm.opt.gravity)
 assert E.tostring(t.find('worldbody').find('light'))==E.tostring(tint.find('worldbody').find('light'))
 assert [x.attrib for x in t.findall('.//light')]==[x.attrib for x in tint.findall('.//light')]
 audit[name]=dict(sha256=sha(dest),changes=changes,physical_arrays_checked=True,lights_unchanged=True)
(out/'variant_manifest.json').write_text(json.dumps(audit,indent=2))
# Clip tabletop polygon in camera space BEFORE perspective divide; previous implementation dropped the entire ROI when one corner was behind the camera.
def clip_polygon(poly,fn):
 result=[]
 for a,b in zip(poly,poly[1:]+poly[:1]):
  fa,fb=fn(a),fn(b)
  if fa>=0: result.append(a)
  if (fa>=0)!=(fb>=0): result.append(a+(b-a)*(fa/(fa-fb)))
 return result

def table_mask(s,K,cam,clip):
 p,r=pp.pose(s['matrices']['Top']); verts=np.array([[-.3,-.6,.025],[.3,-.6,.025],[.3,.6,.025],[-.3,.6,.025]])@r.T+p
 cp,cr=pp.pose(s['matrices'][cam]); q=(verts-cp)@cr; q[:,2]*=-1
 q=clip_polygon(list(q),lambda a:a[2]-clip[0]); q=clip_polygon(q,lambda a:clip[1]-a[2]) if q else []
 if len(q)<3: return np.zeros((pp.H,pp.W),bool),[]
 q=np.array(q); u=np.c_[K[0,0]*q[:,0]/q[:,2]+K[0,2],-K[1,1]*q[:,1]/q[:,2]+K[1,2]]; poly=list(u)
 for fn in (lambda a:a[0],lambda a:pp.W-1-a[0],lambda a:a[1],lambda a:pp.H-1-a[1]):
  poly=clip_polygon(poly,fn) if poly else []
 if len(poly)<3: return np.zeros((pp.H,pp.W),bool),[]
 im=Image.new('L',(pp.W,pp.H),0); ImageDraw.Draw(im).polygon([tuple(x) for x in poly],fill=1); mask=np.asarray(im).astype(bool)
 # Exclude all projected cube bounding boxes, not all robot occlusions.
 for color,n in pp.objects.items():
  p,q=s['objects'][n]; m,_=pp.bboxmask(pp.project(s['matrices'][cam],K,pp.cube_corners(p,q)))
  if m is not None: mask &= ~m
 return mask,[x.tolist() for x in poly]

prior=read(ref/'paired_rgb.json'); stable=[r for r in prior['rows'] if r['capture_quality']['stable_window_pass']]; assert len(stable)==8,len(stable)
excluded=[dict(task=r['task'],phase=r['phase'],reason='source stable-window gate failed',quality=r['capture_quality']) for r in prior['rows'] if not r['capture_quality']['stable_window_pass']]
(out/'excluded_reference_states.json').write_text(json.dumps(excluded,indent=2)); rows=[]; errs=[]
for row in stable:
 task,phase=row['task'],row['phase']; s=row['source_snapshot']; cfg=read(ref/f'pose_{task}'/'pose_config.json'); case=out/f'{task}_{phase}'; case.mkdir(exist_ok=True)
 for name,model in model_paths.items():
  rec=dict(task=task,phase=phase,variant=name,views={}); rows.append(rec)
  try:
   pp.model=model; x=case/(name+'.xml'); poses,table,objs=pp.state_to_xml(s,x)
   for key,cam in [('primary','left_Camera'),('secondary','right_Camera')]:
    old=row['views'][cam]; a_path=ref/old['source_image']; old_mj=ref/old['mujoco_image']; assert sha(a_path)==old['source_sha256'] and sha(old_mj)==old['mujoco_sha256']
    a=np.asarray(Image.open(a_path).convert('RGB')); assert hashlib.sha256(a.tobytes()).hexdigest()==s['frame_metadata'][cam]['rgb_sha256']
    dst=case/f'{name}_{cam}.png'; pp.render(x,cam,dst); b=np.asarray(Image.open(dst).convert('RGB')); K=np.array(cfg['cameras'][key]['K']); cl=cfg['cameras'][key]['clipping']; mask,poly=table_mask(s,K,cam,cl)
    region=pp.regions(s,K,a,b,cam); region.pop('table_projected_roi',None)
    if mask.sum()>=100: region['table_clipped_roi']=dict(**pp.rgbmetrics(a,b,mask),polygon=poly,scope='near/far and screen-clipped geometric ROI, not segmentation; cube boxes excluded; robot occlusion possible')
    else: region['table_clipped_roi']=dict(pixels=int(mask.sum()),polygon=poly,usable=False)
    v=dict(metrics=pp.rgbmetrics(a,b),regions=region,image=str(dst.relative_to(root)),sha256=sha(dst),prior_tint_rgb_exact=bool(np.array_equal(b,np.asarray(Image.open(old_mj).convert('RGB')))) if name=='tint' else None); rec['views'][cam]=v
    if name=='tint':
     overlay=Image.fromarray(a.copy()); ImageDraw.Draw(overlay).line([tuple(p) for p in poly+[poly[0]]],fill=(0,255,0),width=3) if poly else None; overlay.save(case/f'roi_{cam}.png')
     assert v['prior_tint_rgb_exact'],'Selected Tint does not reproduce archived RGB; do not trust ablation'
  except Exception as e: rec['error']=repr(e); errs.append(dict(task=task,phase=phase,variant=name,error=repr(e),traceback=traceback.format_exc()))
  (out/'rows.json').write_text(json.dumps(rows,indent=2,allow_nan=False)); print(task,phase,name,[(k,round(v['metrics']['rgb_mae'],5)) for k,v in rec['views'].items()],rec.get('error'),flush=True)
 # Compact, labeled side-by-side source + all render diagnostics for the left camera; native outputs also retained.
 src=ref/row['views']['left_Camera']['source_image']; W,H=426,240; montage=Image.new('RGB',(W*2,(H+28)*4),(25,25,25)); draw=ImageDraw.Draw(montage)
 for i,(label,p) in enumerate([('Isaac RGB',src)]+[(n,case/f'{n}_left_Camera.png') for n in variants]):
  xx=(i%2)*W; yy=(i//2)*(H+28); draw.text((xx+5,yy+5),label,fill='white')
  if p.exists(): montage.paste(Image.open(p).convert('RGB').resize((W,H),Image.Resampling.LANCZOS),(xx,yy+28))
 montage.save(case/'comparison.png')
# Report diagnostics separately for the exact 8 stable poses and 2 cameras. No automatic model replacement.
summary={}
for name in variants:
 sub=[r for r in rows if r['variant']==name]; views=[(cam,v) for r in sub for cam,v in r['views'].items()];
 summary[name]={cam:dict(count=len(vv),mean_rgb_mae=float(np.mean([v['metrics']['rgb_mae'] for v in vv])) if vv else None,worst_rgb_mae=max((v['metrics']['rgb_mae'] for v in vv),default=None),global_threshold_pass=sum(v['metrics']['rgb_mae']<=.1 and abs(v['metrics']['relative_luma_error'])<=.15 for v in vv),mean_table_roi_mae=float(np.mean([v['regions']['table_clipped_roi']['rgb_mae'] for v in vv if 'rgb_mae' in v['regions']['table_clipped_roi']])) if any('rgb_mae' in v['regions']['table_clipped_roi'] for v in vv) else None,table_roi_count=sum('rgb_mae' in v['regions']['table_clipped_roi'] for v in vv)) for cam in ('left_Camera','right_Camera') for vv in [[v for k,v in views if k==cam]]}
result=dict(stable_reference_count=len(stable),excluded_unstable=len(excluded),expected_outputs=len(stable)*len(variants)*2,actual_outputs=sum(len(r['views']) for r in rows),errors=errs,summary=summary,tint_prior_exact=all(v['prior_tint_rgb_exact'] for r in rows if r['variant']=='tint' for v in r['views'].values()),approved_for_production=False,physical_unit_equivalence=False,scope='Stable archived state replay only. ROI is geometric; actual occlusion and HDR of new variants not verified. No candidate auto-selected.')
result['complete']=bool(not errs and result['actual_outputs']==result['expected_outputs'] and result['tint_prior_exact']); (out/'summary.json').write_text(json.dumps(result,indent=2,allow_nan=False)); print(json.dumps(result,indent=2),flush=True); raise SystemExit(0 if result['complete'] else 2)
