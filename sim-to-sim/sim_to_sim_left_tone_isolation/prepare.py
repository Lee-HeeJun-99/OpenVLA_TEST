import os,hashlib,json
from pathlib import Path
out=Path(os.environ['OUT']); src=Path(os.environ['ORIGINAL']); dest=out/'scripts'; dest.mkdir()
def replace(s,a,b):
    assert s.count(a)==1,(a,s.count(a)); return s.replace(a,b,1)
# Reuse the previously executed synthetic panel scene, not production A0509.
# Fixed exposure, no light, no fitted brightness. Scan emission levels independently.
common='''import math
LEVELS=[.02,.05,.18,.5,.8]
XS=[-.8,-.4,0,.4,.8]
WIDTH=1280; HEIGHT=720; Z=3.; FOCAL=504.761889
FOV=math.degrees(2*math.atan(HEIGHT/(2*FOCAL)))
KEY_COLOR=(1,.94,.84); DOME_COLOR=(.82,.88,1)
CASES=[]
for tone in ('linear','aces'):
 for scale in (.1,1.,4.,12.):
  CASES.append(dict(name=f'{tone}_{scale:g}',tone=tone,ev=0,key=0,dome=0,emission=True,scale=scale))
CASES += [dict(name='gamma_off',tone='linear',ev=0,key=0,dome=0,emission=True,scale=1.,gamma=False,isaac_only=True),dict(name='repeat_aces',tone='aces',ev=0,key=0,dome=0,emission=True,scale=1.),dict(name='dark',tone='linear',ev=0,key=0,dome=0,emission=False,scale=0.)]
'''
(dest/'common.py').write_text(common)
records={}
for name in ('isaac.py','mj.py'):
    raw=(src/name).read_bytes(); records[name]=hashlib.sha256(raw).hexdigest(); s=raw.decode()
    # Replace only the known one-line allowlist, never run unrecognized scripts.
    lines=s.splitlines(True); matches=[i for i,l in enumerate(lines) if l.lstrip().startswith('selected={')]; assert len(matches)==1
    i=matches[0]; indent=lines[i][:len(lines[i])-len(lines[i].lstrip())]; lines[i]=indent+'selected={c["name"] for c in CASES}\n'; s=''.join(lines)
    if name=='isaac.py':
        s=replace(s,"names=['HdrColor','LdrColor','DiffuseAlbedo','SpecularAlbedo','DirectDiffuse','DirectSpecular','IndirectDiffuse','Reflections','EmissionAndForegroundMask','Roughness']","names=['HdrColor','LdrColor']")
        s=replace(s,'Gf.Vec3f(v if case.get(\'emission\') else 0)','Gf.Vec3f(v*case[\'scale\'] if case.get(\'emission\') else 0)')
        # Preserve the source settings and use the exact previously measured native RTX settings for op=6.
        s=replace(s,'  for j in range(40): app.update()','''  for j in range(160): app.update()
  def snapshot():
   result={}
   for n in ('HdrColor','LdrColor'):
    x=ann[n].get_data(); x=x['data'] if isinstance(x,dict) else x
    result[n]=np.asarray(x).copy()
   return result
  early=snapshot()
  for j in range(80): app.update()
  late=snapshot()
  stability={}
  for n in early:
   x=early[n][:,:,:3].astype(np.float64); y=late[n][:,:,:3].astype(np.float64)
   vals=[]
   for pos in XS:
    u=round(WIDTH/2+FOCAL*pos/Z); v=HEIGHT//2
    a=x[v-12:v+13,u-12:u+13]; b=y[v-12:v+13,u-12:u+13]
    vals.append({'mae':float(np.abs(a-b).mean()),'relative_mean_drift':float(abs(a.mean()-b.mean())/max(abs(b.mean()),1e-8))})
   stability[n]=vals
  (out/f'{case["name"]}_stability.json').write_text(json.dumps(stability,indent=2))''')
        # cam.get_rgba is not the authoritative path; retain as diagnostic only.
    else:
        s=replace(s,"mat.set('emission',str(v))","mat.set('emission',str(v*c['scale']))")
        # MJCF emission is nonnegative; record any model validation failure rather than silently clipping.
    compile(s,name,'exec'); (dest/name).write_text(s)
(out/'reused_source_sha256.json').write_text(json.dumps(records,indent=2))
