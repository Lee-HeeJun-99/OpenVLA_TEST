import os,sys,json,subprocess
from pathlib import Path
p=Path(os.environ['OUT']); base=Path(__file__).parent
for name in ('summary.py','mj_summary.py'):
 subprocess.run([sys.executable,str(base/name)],check=True)
i=json.loads((p/'split_summary.json').read_text()); m=json.loads((p/'mj_summary.json').read_text())
s=dict(isaac=i,mj=m['mj'],mj_profile=m.get('mj_profile'),mj_slow_count=len(m.get('mj_slow_frames',[])),diagnostic_gate=bool(i['diagnostic_gate'] and m['diagnostic_gate']),environment_final_approved=False,dynamics_controller_vla_approved=False,exact_exposure_timestamp_verified=False)
(p/'endurance_summary.json').write_text(json.dumps(s,indent=2,allow_nan=False)); print(json.dumps(s,indent=2));sys.exit(0 if s['diagnostic_gate'] else 2)
