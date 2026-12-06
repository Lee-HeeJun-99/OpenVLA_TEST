import json,sys,shutil
from pathlib import Path
import numpy as np
from PIL import Image
root=Path(sys.argv[1]); errors=[]; rows={}; results={}
modes=['baseline_a','separate_early','cycle','separate_b','baseline_b']
for mode in modes:
 try:
  p=root/mode; rr=json.loads((p/'frames.json').read_text()); rows[mode]=rr
  assert len(rr)==9 and (p/'exit_code.txt').read_text().strip()=='0' and not (p/'cleanup_error.txt').exists()
  for r in rr:
   tag=r['tag']; a=np.load(p/(tag+'_rgb.npz'))['data']; b=np.asarray(Image.open(p/(tag+'.png')).convert('RGB')); assert a.dtype==np.uint8 and a.shape==(720,1280,4) and np.array_equal(a[:,:,:3],b)
   if mode.startswith('separate') or mode=='cycle' and r['phase']==1:
    h=np.load(p/(tag+'_hdr.npz'))['data']; assert h.shape==(720,1280,4) and np.issubdtype(h.dtype,np.floating) and np.isfinite(h[:,:,:3]).all() and h[:,:,:3].max()>0
   else: assert not (p/(tag+'_hdr.npz')).exists()
 except Exception as e: errors.append(f'{mode}: {e!r}')
if not errors:
 ref=rows['baseline_a']; names=[f'joint_{i}' for i in range(1,7)]+['gripper_joint_1','gripper_joint_2']
 for mode in modes[1:]:
  for r,b in zip(rows[mode],ref):
   try:
    assert r['tag']==b['tag']; p=root/mode; x=np.asarray(Image.open(p/(r['tag']+'.png')),dtype=float); y=np.asarray(Image.open(root/'baseline_a'/(b['tag']+'.png')),dtype=float)
    s,t=r['post'],b['post']; A,B=np.array(s['camera_matrix']),np.array(t['camera_matrix']); trans=float(np.linalg.norm(A[:3,3]-B[:3,3])); angle=float(np.degrees(np.arccos(np.clip((np.trace(A[:3,:3].T@B[:3,:3])-1)/2,-1,1)))); joint=float(np.max(abs(np.array(s['qpos'])-t['qpos']))); obj=max(float(np.linalg.norm(np.array(s['objects'][k][0])-t['objects'][k][0])) for k in s['objects']); rot=max(float(2*np.degrees(np.arccos(np.clip(abs(np.dot(np.array(s['objects'][k][1])/np.linalg.norm(s['objects'][k][1]),np.array(t['objects'][k][1])/np.linalg.norm(t['objects'][k][1]))),0,1)))) for k in s['objects'])
    mae=float(abs(x-y).mean()); rel=float((r['luma']-b['luma'])/max(b['luma'],1e-9)); state=trans<=.002 and angle<=.1 and joint<=.005 and obj<=.002 and rot<=.1; same=r['settings']==b['settings']; interference=mode=='cycle' and r['phase']==1
    ok=state and same and ((rel<-.4) if interference else (abs(rel)<=.02 and mae<=2))
    results[mode+'/'+r['tag']]=dict(rgb_mae_255=mae,relative_luma=rel,position_m=trans,rotation_deg=angle,joint_rad=joint,object_m=obj,object_rotation_deg=rot,settings_equal=same,passed=ok)
    if not ok and mode!='cycle': errors.append(mode+'/'+r['tag']+' gate failed')
   except Exception as e: errors.append(f'{mode}: {e!r}')
 # HDR repeat comparison across the two independent separate products.
 for r,b in zip(rows['separate_early'],rows['separate_b']):
  tag=r['tag']; h=np.load(root/'separate_early'/(tag+'_hdr.npz'))['data'][:,:,:3].astype(float); j=np.load(root/'separate_b'/(tag+'_hdr.npz'))['data'][:,:,:3].astype(float); rel=float(abs(h-j).mean()/max(abs(h).mean(),1e-9)); results['hdr_repeat/'+tag]={'normalized_mae':rel,'passed':rel<=.05};
  if rel>.05: errors.append('HDR repeat '+tag)
(root/'reference_gate.json').write_text(json.dumps(dict(passed=not errors,errors=errors,results=results,thresholds={'rgb_relative_luma':.02,'rgb_mae_255':2,'hdr_repeat_normalized_mae':.05}),indent=2))
if errors: print(errors); sys.exit(2)
# Cycle is a prohibited path: preserve all individual results, never use it as a reference.
for mode,cap in [('separate_early','capture_a'),('separate_b','capture_b')]:
 p=root/mode; q=root/cap; q.mkdir(exist_ok=True); rr=rows[mode]; r=rr[-1]; tag=r['tag']; shutil.copy2(p/(tag+'.png'),q/'isaac_0.png'); shutil.copy2(p/(tag+'_hdr.npz'),q/'isaac_0_hdr.npz'); (q/'paired_states.json').write_text(json.dumps(dict(names=names,rows=[r]),indent=2))
