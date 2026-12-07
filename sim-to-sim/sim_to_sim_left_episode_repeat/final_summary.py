import json,os
from pathlib import Path
p=Path(os.environ['OUT'])
def read(n):
 f=p/n;return json.loads(f.read_text()) if f.exists() else {}
i=read('isaac_repeat_summary.json');m=read('mj_repeat_summary.json');codes=read('phase_exit_codes.json');passed=bool(i.get('all_diagnostic_pass') and m.get('diagnostic_pass') and all(codes.get(k)==0 for k in ('isaac','isaac_summary','mj')))
r=dict(diagnostic_pass=passed,phase_exit_codes=codes,isaac_pass=i.get('all_diagnostic_pass',False),mj_pass=m.get('diagnostic_pass',False),environment_final_approved=False,exact_exposure_timestamp_verified=False,scope='50 simulated seconds per episode; explicit state restore; no dynamics/controller/VLA approval')
(p/'episode_repeat_summary.json').write_text(json.dumps(r,indent=2));print(json.dumps(r,indent=2));raise SystemExit(0 if passed else 2)
