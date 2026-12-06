"""Archived Isaac snapshots vs fresh MuJoCo fixed-state replay; no integration."""
import os,json,traceback,hashlib
from pathlib import Path
import numpy as np
from PIL import Image
import mujoco as mj
import pair_poses as pp
root=Path(os.environ['OUT']); ref=Path(os.environ['REF']); old=pp.read(ref/'paired_rgb.json'); prev=pp.read(root/'previous_prephysics_summary.json'); th=prev['thresholds']
rows=[]; errors=[]; results=root/'static'; results.mkdir()
def save():
 stable=[r for r in rows if r['stable_source']]; good=[r for r in stable if r.get('geometry_pass')]; views=[v for r in stable for v in r.get('views',{}).values()]; required_missing=prev['gates']['G06']['missing_required']; result=dict(scope='Archived Isaac capture, fresh zero-step MuJoCo replay. No fresh Isaac capture or dynamic stepping.',rows=rows,errors=errors,stable_geometry_count=len(good),stable_expected=8,rgb_views=len(views),rgb_diagnostic_pass_count=sum(v['rgb_threshold_pass'] for v in views),rgb_exact_reproduction_count=sum(v['archived_rgb_exact'] for v in views),missing_required_source_poses=required_missing,G03='PARTIAL: raw authored collision geometry only; cooked PhysX shape unverified',G06='PARTIAL: missing required source pose',G07='PARTIAL: actual renderer clipping/distortion not independently verified',G08='NOT_APPROVED: RGB diagnostics only; HDR stage and physical equivalence unverified',G09='UNCHANGED',G10='UNCHANGED',G11='BLOCKED',approved_for_physics_alignment=False,approved_for_production=False)
 (root/'static_summary.json').write_text(json.dumps(result,indent=2,allow_nan=False))
for item in old['rows']:
 task,phase=item['task'],item['phase']; s=item['source_snapshot']; stable=bool(item['capture_quality']['stable_window_pass']); r=dict(task=task,phase=phase,stable_source=stable,views={}); rows.append(r)
 try:
  case=results/f'{task}_{phase}'; case.mkdir(); xml=case/'state.xml'; poses,table,objs=pp.state_to_xml(s,xml)
  r.update(poses=poses,table=table,objects=objs)
  # Verify replay keyframe is exactly the requested joint/object state, without stepping.
  m=mj.MjModel.from_xml_path(str(xml)); d=mj.MjData(m); key=mj.mj_name2id(m,mj.mjtObj.mjOBJ_KEY,'home'); mj.mj_resetDataKeyframe(m,d,key); mj.mj_forward(m,d)
  assert np.array_equal(d.qpos,pp.d.qpos) and np.array_equal(d.qvel,pp.d.qvel) and d.time==0
  def passed(v): return v['position_mm']<=th['world_fk_position_mm'] and v['rotation_deg']<=th['world_fk_rotation_deg'] and v['base_relative']['position_mm']<=th['base_relative_fk_position_mm'] and v['base_relative']['rotation_deg']<=th['base_relative_fk_rotation_deg']
  r['geometry_pass']=all(passed(v) for v in poses.values()); r['physics_steps']=0
  if stable:
   cfg=pp.read(ref/f'pose_{task}'/'pose_config.json')
   for key,cam in [('primary','left_Camera'),('secondary','right_Camera')]:
    oldv=item['views'][cam]; src=ref/oldv['source_image']; prior=ref/oldv['mujoco_image']; assert pp.sha(src)==oldv['source_sha256'] and pp.sha(prior)==oldv['mujoco_sha256']; a=np.asarray(Image.open(src).convert('RGB')); assert hashlib.sha256(a.tobytes()).hexdigest()==s['frame_metadata'][cam]['rgb_sha256']
    dst=case/f'{cam}.png'; pp.render(xml,cam,dst); b=np.asarray(Image.open(dst).convert('RGB')); metrics=pp.rgbmetrics(a,b); K=np.asarray(cfg['cameras'][key]['K']); regions=pp.regions(s,K,a,b,cam)
    exact=bool(np.array_equal(b,np.asarray(Image.open(prior).convert('RGB')))); r['views'][cam]=dict(metrics=metrics,regions=regions,source_K=K.tolist(),archived_rgb_exact=exact,rgb_threshold_pass=bool(metrics['rgb_mae']<=th['diagnostic_rgb_mae'] and abs(metrics['relative_luma_error'])<=th['diagnostic_rgb_relative_luma']),image=str(dst.relative_to(root)))
    montage=Image.new('RGB',(2560,720)); montage.paste(Image.fromarray(a),(0,0)); montage.paste(Image.fromarray(b),(1280,0)); montage.save(case/f'{cam}_comparison.jpg',quality=90)
 except Exception as e:
  r['error']=repr(e); errors.append(dict(task=task,phase=phase,error=repr(e),traceback=traceback.format_exc()))
 print(task,phase,stable,r.get('geometry_pass'),len(r['views']),r.get('error',''),flush=True); save()
assert not errors and len([r for r in rows if r['stable_source']])==8 and sum(len(r['views']) for r in rows)==16
