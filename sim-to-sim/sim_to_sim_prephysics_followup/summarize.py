import os,json
from pathlib import Path
r=Path(os.environ['ROOT'])
def load(p):
 try:return json.loads((r/p).read_text())
 except (OSError,ValueError):return None
phase=dict((k,int(v)) for k,v in (x.split('\t') for x in (r/'phase_status.tsv').read_text().splitlines()))
live=load('live/summary.json') or {}; sync=load('sync_isaac/summary.json') or {}; hdr=load('hdr_archive_audit.json') or {}; ref=load('reference_check.json') or {}
tags=('hold','moving','hold_repeat'); complete=all(live.get(t,{}).get('frames')==600 and live[t].get('physics_steps')==3600 for t in tags)
# Exact prior RGB/physics state equivalence on the common trajectories is an extra regression check.
reg={}
for tag in tags:
 new=load(f'live/{tag}.json'); old=None
 # compare two independent hold runs even if original archive has been cleaned up
 if tag=='hold_repeat': old=load('live/hold.json')
 if new and old:
  a,b=new['frames'],old['frames']; reg[tag]=len(a)==len(b)==600 and all(x['rgb_sha256']==y['rgb_sha256'] and x['qpos']==y['qpos'] and x['qvel']==y['qvel'] for x,y in zip(a,b))
result=dict(phase_exit_codes=phase,integrity_ok=(r/'integrity.ok').exists(),reference_ok=ref.get('pass_reference',False),marker_gate=sync.get('pass',False),hdr_archive_audit_complete=hdr.get('stable_pairs')==8,live_complete=complete,live_timing_pass=complete and all(live[t].get('pass') for t in tags),historical_rgb_exact={t:live.get(t,{}).get('historical_rgb_exact') for t in tags},material_inventory_complete=phase.get('material_inventory')==0 and (r/'material_inventory.json').is_file(),hold_repeat_exact=reg.get('hold_repeat',False),hold_stability={t:live.get(t,{}).get('hold_stability_pass') for t in tags},approved_for_physics_alignment=False,approved_for_production=False,remaining=['G03 cooked collision surfaces','G06 unstable close and missing blue lift','G07 runtime clipping/distortion','G08 BRDF and physical radiometry, right HDR','G09 exact exposure timestamp','G10 intermittent stall root cause','G11 actual VLA tensor/weights'],scope='Diagnostic tests only; physics/controller unchanged. No stall recurrence does not prove repair.')
(r/'followup_summary.json').write_text(json.dumps(result,indent=2)); print(json.dumps(result,indent=2)); raise SystemExit(0 if all(result[k] for k in ('integrity_ok','reference_ok','marker_gate','hdr_archive_audit_complete','material_inventory_complete','live_timing_pass','hold_repeat_exact')) else 2)
