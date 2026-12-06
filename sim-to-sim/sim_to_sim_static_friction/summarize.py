import json,os,statistics
from pathlib import Path
p=Path(os.environ['RESPONSE_DIR']); groups={}
for name in ('isaac','mujoco'):
 f=p/(name+'.json')
 if not f.exists():print(name,'MISSING');continue
 for r in json.loads(f.read_text()):groups.setdefault((name,r['variant'],r['surface'],r['mode']),[]).append(r['mu'])
for key,v in sorted(groups.items()):
 good=[x for x in v if x is not None];print(*key,'valid',len(good),'/',len(v),'median',statistics.median(good) if good else None,'values',v)
print('No automatic model update. Effective pair coefficients only; intrinsic coefficients and combine rules not established.')
