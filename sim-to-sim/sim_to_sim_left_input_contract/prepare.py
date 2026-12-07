import sys, json, tarfile, hashlib, shutil
from pathlib import Path
out=Path(sys.argv[1]); fixed=Path(sys.argv[2]); timing=Path(sys.argv[3]); direct=Path(sys.argv[4]); ref=out/'reference';ref.mkdir(exist_ok=True)
def sha(p):
 h=hashlib.sha256()
 with p.open('rb') as f:
  for b in iter(lambda:f.read(4*1024*1024),b''):h.update(b)
 return h.hexdigest()
def select(p,expected,names):
 assert sha(p)==expected, ('archive mismatch',p)
 with tarfile.open(p,'r:gz') as t:
  for n in names:
   m=t.getmember('./'+n);assert m.isfile(),n
   dst=ref/n;dst.parent.mkdir(parents=True,exist_ok=True)
   with t.extractfile(m) as f,dst.open('wb') as g:shutil.copyfileobj(f,g)
poses=['red_pregrasp','red_approach','red_close','red_lift','yellow_pregrasp','yellow_approach','yellow_lift','blue_pregrasp','blue_approach']
select(fixed,'2c89bfbdc86d2c4e2e28af0d0ffe623906a78b6985deeb8f4add05829904f528',['fresh_capture.json','fixed_summary.json']+[f'fresh/{p}/state.xml' for p in poses])
select(timing,'e51baa21bdbed337855e7aab4ef8cf501a5cc0bb26568c39dcbdcb20f769b88a',['followup_summary.json','sync_isaac/summary.json','sync_isaac/isaac_config.json','live/summary.json','live/config.json'])
select(direct,'0d854a687cc090860bc1aec925c22c2e4fb675b7cb16cc0ad038d9fbc9f196e6',['direct_audit_summary.json'])
# Sanitize archived summary outputs to Left-only evidence, never read Depth arrays or Right images.
a=json.loads((ref/'fresh_capture.json').read_text()); b=json.loads((ref/'fixed_summary.json').read_text())
for r in a:
 r['views']={'left_Camera':r['views']['left_Camera']};r['state']['matrices'].pop('right_Camera',None)
 for k in list(r['views']['left_Camera']):
  if k.startswith('depth_'):r['views']['left_Camera'].pop(k)
 r['views']['left_Camera']['freshness_proof']={k:v for k,v in r['views']['left_Camera']['freshness_proof'].items() if not k.startswith('depth_')}
for r in b['rows']:
 r['views']={'left_Camera':r['views']['left_Camera']};r['poses'].pop('right_Camera',None)
(ref/'fresh_capture.json').write_text(json.dumps(a,indent=2));(ref/'fixed_summary.json').write_text(json.dumps(b,indent=2))
assert len(a)==len(b['rows'])==9 and all(x['physics_ticks']==0 for x in a)
print('Nine archived left RGB pose contracts and historical timing summaries extracted; no depth/RGB arrays read.')
