import os, json, math, hashlib, xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
import mujoco as mj
out=Path(os.environ['OUT']);ref=out/'reference'
def load(p):return json.loads(p.read_text())
def dump(n,x):(out/n).write_text(json.dumps(x,indent=2,allow_nan=False))
def angle(a,b):
 a=np.array(a);b=np.array(b);return float(np.degrees(np.arccos(np.clip(np.dot(a,b)/(np.linalg.norm(a)*np.linalg.norm(b)),-1,1))))
def attr(p,k):return p['attributes'].get(k,{}).get('value')
a=load(out/'isaac_contract.json'); rows=load(ref/'fresh_capture.json');fixed=load(ref/'fixed_summary.json')['rows']; hist=load(ref/'sync_isaac/summary.json');live=load(ref/'live/summary.json');lcfg=load(ref/'live/config.json'); records=[]
assert len(a['lights'])==2,'Unexpected lights; manual audit needed'
direct=next(x for x in a['lights'] if x['type']=='DistantLight');dome=next(x for x in a['lights'] if x['type']=='DomeLight')
for r,f in zip(rows,fixed):
 pose=r['task']+'_'+r['phase']; assert (r['task'],r['phase'])==(f['task'],f['phase'])
 x=ref/'fresh'/pose/'state.xml';m=mj.MjModel.from_xml_path(str(x));d=mj.MjData(m)
 cam=mj.mj_name2id(m,mj.mjtObj.mjOBJ_CAMERA,'left_Camera');home=mj.mj_name2id(m,mj.mjtObj.mjOBJ_KEY,'home');assert cam>=0 and home>=0
 mj.mj_resetDataKeyframe(m,d,home);mj.mj_forward(m,d)
 assert m.nlight==2 and m.vis.headlight.active==0
 ids=np.asarray(m.light_texid);di=int(np.flatnonzero(ids<0)[0]);ei=int(np.flatnonzero(ids>=0)[0]);assert sum(ids<0)==sum(ids>=0)==1
 k=360/math.tan(math.radians(float(m.cam_fovy[cam]))/2);K=np.array([[k,0,640],[0,k,360],[0,0,1.]])
 ext=float(m.stat.extent);clip=[float(m.vis.map.znear)*ext,float(m.vis.map.zfar)*ext];v=r['views']['left_Camera'];archK=np.array(v['K']);arcclip=np.array(v['clipping_range']);curK=np.array(a['K']);curclip=np.array(a['clipping_range']);tree=ET.parse(x); tx=tree.find('.//texture[@name="source_dome"]');assert tx is not None
 # XML color values compare the authored representation, not decoded radiance.
 mjdome=list(map(float,tx.get('rgb1').split()));lights=dict(direct_direction_error_deg=angle(d.light_xdir[di],direct['world_minus_z']),direct_intensity_error=abs(float(m.light_intensity[di])-float(attr(direct,'inputs:intensity'))),dome_intensity_error=abs(float(m.light_intensity[ei])-float(attr(dome,'inputs:intensity'))),direct_color_max_abs=float(np.max(np.abs(np.asarray(m.light_diffuse[di])-np.asarray(attr(direct,'inputs:color'))))),dome_xml_color_max_abs=float(np.max(np.abs(np.array(mjdome)-np.array(attr(dome,'inputs:color'))))),direct_type=int(m.light_type[di]),dome_type=int(m.light_type[ei]),source_direct_angle=attr(direct,'inputs:angle'),source_direct_normalize=attr(direct,'inputs:normalize'))
 rec=dict(pose=pose,K_archive_max_abs_px=float(np.max(np.abs(K-archK))),K_live_max_abs_px=float(np.max(np.abs(K-curK))),clip_config_m=clip,clip_archive_max_abs_m=float(np.max(np.abs(np.array(clip)-arcclip))),clip_live_max_abs_m=float(np.max(np.abs(np.array(clip)-curclip))),mj_physics_dt=float(m.opt.timestep),configured_resolution=[int(m.vis.global_.offwidth),int(m.vis.global_.offheight)],archived_left_pose=f['poses']['left_Camera'],archived_rgb_mae=f['views']['left_Camera']['metrics']['rgb_mae'],archived_rgb_pass=f['views']['left_Camera']['rgb_pass'],marker_accepted=bool(v['freshness_proof']['accepted']),lights=lights)
 rec['config_match']=bool(rec['K_live_max_abs_px']<=.001 and rec['K_archive_max_abs_px']<=.001 and rec['clip_live_max_abs_m']<=1e-5 and rec['clip_archive_max_abs_m']<=1e-5 and rec['configured_resolution']==[1280,720] and abs(rec['mj_physics_dt']-1/60)<1e-9 and lights['direct_direction_error_deg']<=.01 and max(lights[k] for k in ('direct_intensity_error','dome_intensity_error','direct_color_max_abs','dome_xml_color_max_abs'))<=1e-5)
 records.append(rec);dump('model_contract_rows.json',records)
# Keep prior optical failures explicit, rather than silently replacing them with a new PASS.
settings=a['rtx_settings']; exp={k:settings.get('/rtx/post/tonemap/'+k) for k in ('fNumber','cameraShutter','filmIso')}; expmatch=all(isinstance(exp[k],(int,float)) and abs(exp[k]-v)<1e-5 for k,v in [('fNumber',5.),('cameraShutter',50.),('filmIso',100.)])
product=next(p for p in a['render_products'] if p['path']==a['selected_render_product'])
configpass=all(r['config_match'] for r in records) and a['frequency']==10 and product['resolution']==[1280,720] and a['projection']=='perspective' and expmatch
s=dict(scope='configuration contract and historical timing evidence; no renderer physical equivalence or production approval',config_match=bool(configpass),configuration_poses=sum(r['config_match'] for r in records),native_frequency=a['frequency'],native_resolution=product['resolution'],exposure_settings=exp,exposure_match=bool(expmatch),historical_rgb_mae_mean=float(np.mean([r['archived_rgb_mae'] for r in records])),historical_rgb_pass_count=sum(r['archived_rgb_pass'] for r in records),historical_rgb_gate_preserved=True,proposed_visual_domain_gap_not_certified=True,archived_marker_pass_count=sum(r['marker_accepted'] for r in records),archived_same_tick={k:hist.get(k) for k in ('frames','within_5px','rmse_px','max_error_px','max_schedule_error_s','best_lag','pass')},archived_live_frames=sum(v['frames'] for v in live.values()),archived_deadline_misses=sum(v['deadline_misses'] for v in live.values()),archived_live_scheduler=lcfg.get('scheduler'),hold_stability={k:v.get('hold_stability_pass') for k,v in live.items()},live_wrapper_vs_annotator_mae=[r['wrapper_vs_annotator_mae'] for r in a['frames'] if r['mode']=='wrapper_and_rgb'],runtime_clipping_image_certified=False,runtime_distortion_certified=False,physical_light_units_certified=False,exact_exposure_timestamp_certified=False,vla_runtime_tensor_certified=False,approved_for_physics_alignment=False)
dump('contract_summary.json',s);print(json.dumps(s,indent=2))
