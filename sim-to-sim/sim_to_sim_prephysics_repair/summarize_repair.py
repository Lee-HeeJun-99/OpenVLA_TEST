"""Do not turn diagnostics into production approval; preserve all prior unresolved gates."""
import json,os
from pathlib import Path
root=Path(os.environ['ROOT'])
def load(p):
 try:return json.loads((root/p).read_text())
 except (OSError,ValueError):return None
phases={}
for row in (root/'phase_status.tsv').read_text().splitlines():
 k,v=row.split('\t'); phases[k]=int(v)
ref=load('reference_check.json'); optical=load('optical/summary.json'); sync=load('sync_isaac/summary.json'); profile=load('profile/summary.json')
# Diagnostic completion requires all outputs and original reference/restore integrity, not diagnostic acceptance.
profile_tags=('hold_A','fixed_112','moving_A','hold_B')
profile_complete=bool(profile and all(tag in profile and profile[tag].get('frames')==600 and not profile[tag].get('error') for tag in profile_tags))
profile_accept=bool(profile_complete and all(profile[tag].get('pass') for tag in profile_tags))
opt_complete=bool(optical and optical.get('complete') and optical.get('actual_outputs')==96)
sync_complete=bool(sync and sync.get('frames')==100)
integ=(root/'integrity.ok').is_file()
result=dict(schema_version=1,reference_ok=bool(ref and ref.get('pass_reference')),integrity_ok=integ,phase_exit_codes=phases,optical_diagnostic_complete=opt_complete,sync_diagnostic_complete=sync_complete,profile_diagnostic_complete=profile_complete,profile_all_deadlines_and_rgb_pass=profile_accept,isaac_marker_gate_pass=bool(sync and sync.get('pass')),approved_for_physics_alignment=False,approved_for_production=False,physical_unit_equivalence=False,physics_or_controller_tuning_performed=False,notes=['Prior G03/G06/G07/G08/G09/G10/G11 remain open until evidence is reviewed.','Optical single-factor ablation uses archived stable states; it neither selects a production candidate nor validates new HDR.','Marker pass is indirect frame-state evidence, not an exact GPU exposure timestamp.','Instrumented state replay does not repeat live physics and cannot certify G10 integration. Absence of a stall does not prove root cause fixed.','Telemetry is optional and sampling may perturb timing. No GPU event attribution without supporting evidence.'])
result['all_diagnostics_complete']=bool(result['reference_ok'] and integ and opt_complete and sync_complete and profile_complete)
(root/'repair_summary.json').write_text(json.dumps(result,indent=2)); print(json.dumps(result,indent=2))
raise SystemExit(0 if result['all_diagnostics_complete'] and profile_accept and result['isaac_marker_gate_pass'] else 2)
