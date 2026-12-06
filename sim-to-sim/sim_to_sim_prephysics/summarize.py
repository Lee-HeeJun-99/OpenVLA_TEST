import os,json,math,hashlib
from pathlib import Path
r=Path(os.environ['ROOT']); g={}
def read(p,default=None):
 try: return json.loads((r/p).read_text())
 except (OSError,ValueError): return default
phase={}
try:
 for l in (r/'phase_status.tsv').read_text().splitlines():
  k,v=l.split('\t',1); phase[k]=int(v)
except Exception: pass
static=read('static_checks.json',{}); rgb=read('paired_rgb.json',{'rows':[],'errors':[]}); rows=rgb['rows']; hdr=read('paired_hdr.json',[]); live=read('live/summary.json',{}); isc=read('sync_isaac/summary.json'); msc=read('sync_mujoco/summary.json'); control=read('source_rgb_control.json',[])
thresholds=dict(joint_parent_anchor_m=1e-4,geometry_vertex_m=1e-6,body_mass_relative=1e-5,body_com_m=1e-5,body_inertia_relative=1e-5,world_fk_position_mm=2,world_fk_rotation_deg=.1,base_relative_fk_position_mm=.2,base_relative_fk_rotation_deg=.05,camera_intrinsic_px=.01,diagnostic_rgb_mae=.10,diagnostic_rgb_relative_luma=.15,diagnostic_cube_roi_mae=.15,diagnostic_table_roi_mae=.12,marker_px=5,marker_rmse_px=3,frame_deadline_ms=100,hold_arm_deg=.1,hold_finger_mm=.5,hold_camera_mm=2)
def put(k,status,**kw):
 assert status in ('CONFIG_PASS','MEASUREMENT_PASS','PARTIAL','FAIL','BLOCKED'); g[k]=dict(status=status,**kw)
def sgate(k,default='BLOCKED'):
 a=static.get(k,{}); return a.get('status',default)
# Only integrity actually checked after restoring files qualifies.
integrity=(r/'integrity.ok').exists(); tint=r/'tint.xml'; th=hashlib.sha256(tint.read_bytes()).hexdigest() if tint.exists() else None; expected='2aa6f4798cb28e46c8da37a8ac8385d737134ae582bcbb43a8918117a7ec426b'
put('G01','CONFIG_PASS' if integrity and th==expected and phase.get('candidate')==0 and (r/'isaac_dependencies.sha256.json').is_file() else 'FAIL' if th and th!=expected or (r/'integrity.failed').exists() else 'PARTIAL' if integrity and th==expected else 'BLOCKED',final_tint_sha256=th,expected_sha256=expected,integrity_verified=integrity,source_dependencies_recorded=(r/'isaac_dependencies.sha256.json').is_file(),evidence=['before.sha256','integrity.log','candidate_manifest.json'])
for k in ('G02','G03','G04','G05'):
 a=static.get(k,{}); put(k,a.get('status','BLOCKED'),detail='static_checks.json',**{n:a[n] for n in ('raw_geometry_pass','verified_count','expected_count','cooked_physx_hull_verified','actual_contact_surface_verified','gravity_error','source_hz','mj_hz','scope','note') if n in a})
# Multi-pose geometry test: measured stable source capture required; no base position override.
stable=[a for a in rows if a.get('capture_quality',{}).get('stable_window_pass') and 'poses' in a and not a.get('error') and len(a.get('views',{}))==2]
required={(t,p) for t in ['red','yellow','blue'] for p in ['pregrasp','approach']}|{('red','close'),('red','lift')}; covered={(a['task'],a['phase']) for a in stable}; fks=[]
for a in stable:
 poses=a['poses']; w=max(v['position_mm'] for v in poses.values()); z=max(v['rotation_deg'] for v in poses.values()); br=max(v['base_relative']['position_mm'] for v in poses.values()); bz=max(v['base_relative']['rotation_deg'] for v in poses.values()); ok=w<=2 and z<=.1 and br<=.2 and bz<=.05
 fks.append(dict(task=a['task'],phase=a['phase'],max_world_mm=w,max_world_deg=z,max_relative_mm=br,max_relative_deg=bz,pass_check=ok))
put('G06','FAIL' if any(not f['pass_check'] for f in fks) else 'MEASUREMENT_PASS' if required<=covered else 'PARTIAL' if fks else 'BLOCKED',stable_count=len(stable),required_pose_count=len(required),missing_required=[list(x) for x in sorted(required-covered)],pose_checks=fks,base_pose_not_overwritten=True)
camconfig=sgate('G07_CONFIG'); camp=[]
for a in stable:
 for n in ('left_Camera','right_Camera'):
  v=a['poses'][n]; camp.append(dict(task=a['task'],phase=a['phase'],camera=n,position_mm=v['position_mm'],rotation_deg=v['rotation_deg'],pass_check=v['position_mm']<=2 and v['rotation_deg']<=.1))
put('G07','FAIL' if camconfig=='FAIL' or any(not v['pass_check'] for v in camp) else 'PARTIAL' if camconfig=='CONFIG_PASS' else 'BLOCKED',camera_config_status=camconfig,pose_checks=camp,exact_renderer_clipping_and_distortion_not_fully_verified=True,detail='static_checks.json:G07_CONFIG; paired_rgb.json; sync_isaac/summary.json; sync_mujoco/summary.json')
# Optical diagnostics use fixed candidate and provisional tolerances; physical light units are not claimed.
opt=[]; visible=set(); table=set(); hmap={(a['task'],a['phase']):a for a in hdr if not a.get('error') and 'hdr_mae' in a}; controls=[x for x in control if x.get('matched')]
for a in stable:
 v=a['views']['left_Camera']; met=v['metrics']; regs=v['regions']; task=a['task']; col=regs.get(task,{}); tb=regs.get('table_projected_roi',{});
 if col.get('visible_color_evidence'): visible.add(task)
 if tb.get('pixels',0)>=100: table.add(task)
 ok=met['rgb_mae']<=.10 and abs(met['relative_luma_error'])<=.15 and (not col.get('visible_color_evidence') or col.get('rgb_mae',1)<=.15) and (not tb or tb.get('rgb_mae',1)<=.12)
 opt.append(dict(task=task,phase=a['phase'],rgb_mae=met['rgb_mae'],relative_luma=met['relative_luma_error'],cube_color_evidence=col.get('visible_color_evidence',False),table_roi_pixels=tb.get('pixels',0),hdr_available=(task,a['phase']) in hmap,diagnostic_threshold_pass=ok))
optfail=any(not x['diagnostic_threshold_pass'] for x in opt) or any(not x.get('rgb_preserved') for x in controls)
optcomplete=required<=covered and visible=={'red','yellow','blue'} and table=={'red','yellow','blue'} and all(x['hdr_available'] for x in opt) and len([x for x in controls if x.get('rgb_preserved')])>=2
put('G08','FAIL' if optfail else 'PARTIAL' if opt else 'BLOCKED',diagnostic_pass=bool(optcomplete and not optfail),fixed_candidate='Tint',source_rgb_control_matched=len(controls),source_rgb_control_pass_count=sum(bool(x.get('rgb_preserved')) for x in controls),target_cube_color_evidence=sorted(visible),table_projected_roi_tasks=sorted(table),pose_diagnostics=opt,hdr_rows=len(hmap),physical_unit_equivalence=False,exact_dynamic_rgb_hdr_alignment=False,scope='RGB and exposed HDR comparison at stable poses, projected ROIs not segmentation. Thresholds are diagnostic, not physical equivalence or VLA acceptance.')
liveok=bool(live and set(live)=={'hold','moving'} and all(x.get('pass') and x.get('frames',0)>=600 for x in live.values())); syncok=bool(isc and msc and isc.get('pass') and msc.get('pass') and liveok)
put('G09','PARTIAL' if syncok else 'FAIL' if isc is not None and not isc.get('pass') or msc is not None and not msc.get('pass') or live and not liveok else 'BLOCKED',visual_state_marker_pass=syncok,isaac=isc,mujoco=msc,exact_gpu_exposure_timestamp_verified=False,scope='60 Hz physical updates and 10 Hz frame dispatch; visual tick code verifies frame content. No claim of hard-real-time individual physics ticks or exact exposure instant.')
put('G10','MEASUREMENT_PASS' if liveok else 'FAIL' if live else 'BLOCKED',final_tint_model_hash=th,live=live,controller_hold_stability=live.get('hold',{}).get('hold_stability_pass'),hold_stability_is_separate_from_render_timing=True)
inv=read('vla_inventory.json',{}); put('G11','BLOCKED',source_inventory_files=inv.get('source_files_with_matches',0),actual_entrypoint_verified=False,preprocessor_tensor_identity_verified=False,model_weights_identity_verified=False,evidence='vla_inventory.json',note='Actual active VLA input path and processor/model tensor equality require a verified entrypoint/runtime test; source inventory only.')
allowed={'CONFIG_PASS','MEASUREMENT_PASS'}; full=all(x['status'] in allowed for x in g.values()); failed=[k for k,x in g.items() if x['status']=='FAIL']; blocked=[k for k,x in g.items() if x['status'] in ('PARTIAL','BLOCKED')]
put('G12','MEASUREMENT_PASS' if full else 'FAIL' if failed else 'BLOCKED',failed=failed,not_fully_verified=blocked,prephysics_approval=full)
summary=dict(schema_version=1,approved_for_physics_alignment=full,approved_for_production=False,physics_or_controller_tuning_performed=False,thresholds=thresholds,phase_exit_codes=phase,gates=g,notes=['Original Isaac Sim retained as reference. No RGB fitting or light multiplier applied.','Runtime rendering checks can fail independently of physics-hold behavior.','Pending physical contact, optical unit and VLA runtime equivalence are not converted to PASS.','G12 requires all gates complete. Thresholds are provisional diagnostics.'])
(r/'prephysics_summary.json').write_text(json.dumps(summary,indent=2,allow_nan=False)); lines=['# Pre-Physics Revalidation','',f'Approval: {full}', '', '| Gate | Status |','|---|---|']+[f'| {k} | {x["status"]} |' for k,x in g.items()]+['','Review prephysics_summary.json and per-stage evidence. No tuning was performed.']; (r/'prephysics_summary.md').write_text('\n'.join(lines)+'\n')
print(json.dumps({k:x['status'] for k,x in g.items()},indent=2),flush=True); raise SystemExit(0 if full else 2)
