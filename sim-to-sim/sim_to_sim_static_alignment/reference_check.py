"""Check archived reference data actually consumed by the diagnostic."""
import os,json,hashlib,xml.etree.ElementTree as E
from pathlib import Path
from collections import Counter
from common import srgb_encode
ref=Path(os.environ['REF']); out=Path(os.environ['OUT']); model=Path(os.environ['MODEL'])
read=lambda p:json.loads(p.read_text()); sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
assert sha(model)=='694bf6b425bf23b56d05820d85887a0108197851d813a75f7a6e536d18a7c0d8'
assert sha(ref/'tint.xml')==sha(out/'tint.xml')=='2aa6f4798cb28e46c8da37a8ac8385d737134ae582bcbb43a8918117a7ec426b'
a=E.parse(model).getroot(); b=E.parse(out/'tint.xml').getroot(); assert len(list(a.iter()))==len(list(b.iter()))
parents={y:x for x in b.iter() for y in x}; changes=Counter()
for x,y in zip(a.iter(),b.iter()):
 assert x.tag==y.tag and set(x.attrib)==set(y.attrib) and len(x)==len(y)
 for k,v in x.attrib.items():
  if v==y.get(k): continue
  assert k=='rgba' and x.tag in ('material','geom')
  orig=list(map(float,v.split())); enc=list(map(float,y.get(k).split())); assert len(orig)==len(enc)==4
  assert all(abs(srgb_encode(c)-d)<1e-15 for c,d in zip(orig[:3],enc[:3])) and orig[3]==enc[3]
  n=y.get('name',''); p=parents.get(y); pn=p.get('name','') if p is not None else ''
  g='robot' if n.startswith('source_robot_') else 'table' if n in ('oak','source_uv_Top') else 'floor' if n in ('turf','source_uv_floor') else 'cube' if pn in ('Cube_7cm','YellowCube','BlueCube') else 'legs' if n.startswith('Leg') else None
  assert g,(n,pn); changes[g]+=1
assert dict(changes)==dict(robot=36,table=2,floor=2,cube=3,legs=4),changes
prior=read(ref/'paired_rgb.json'); assert prior['model_sha256']==sha(out/'tint.xml')
rows=prior['rows']; stable=[r for r in rows if r['capture_quality']['stable_window_pass']]; assert len(stable)==8
n=0
for r in stable:
 assert set(r['views'])=={'left_Camera','right_Camera'}
 for v in r['views'].values():
  assert sha(ref/v['source_image'])==v['source_sha256'] and sha(ref/v['mujoco_image'])==v['mujoco_sha256']; n+=2
seqs={}
for tag in ('hold','moving'):
 rr=read(ref/'live'/f'{tag}.json')['frames']; assert len(rr)==600 and [x['frame'] for x in rr]==list(range(600))
 assert all(len(x['rgb_sha256'])==64 and all(isinstance(x[k],list) for k in ('qpos','qvel','ctrl')) for x in rr)
 seqs[tag]=dict(frames=len(rr),original_deadline_misses=sum(x['completion_ms']>100 for x in rr),original_internal_over_100=sum(x['render_internal_ms']>100 for x in rr))
result=dict(pass_reference=True,tint_sha256=sha(out/'tint.xml'),changed_rgba_by_class=dict(changes),stable_poses=[dict(task=r['task'],phase=r['phase']) for r in stable],excluded_poses=[dict(task=r['task'],phase=r['phase']) for r in rows if not r['capture_quality']['stable_window_pass']],checked_reference_images=n,previous_state_sequences=seqs)
(out/'reference_check.json').write_text(json.dumps(result,indent=2)); print(json.dumps(result,indent=2))
