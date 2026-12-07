import os,json,math,sys
from pathlib import Path
import numpy as np
from PIL import Image
out=Path(os.environ['OUT']); sys.path.insert(0,str(out/'scripts')); from common import *
rows=[]
for c in CASES:
 n=c['name']; stability=json.loads((out/f'{n}_stability.json').read_text())
 for engine in ('isaac','mujoco'):
  if engine=='mujoco' and c.get('isaac_only'): continue
  hp=out/(f'{n}_HdrColor.npz' if engine=='isaac' else f'mj_{n}.npz'); h=np.load(hp)['data'][:,:,:3].astype(np.float64)
  if engine=='isaac':
   l=np.load(out/f'{n}_LdrColor.npz')['data'][:,:,:3]; assert l.dtype==np.uint8, (n,l.dtype); l=l.astype(np.float64)/255
  else:
   l=np.asarray(Image.open(out/f'mj_{n}.png').convert('RGB'),dtype=np.float64)/255
  assert h.shape==l.shape==(HEIGHT,WIDTH,3) and np.isfinite(h).all() and np.isfinite(l).all(),(engine,n)
  for i,(pos,level) in enumerate(zip(XS,LEVELS)):
   u=round(WIDTH/2+FOCAL*pos/Z); v=HEIGHT//2; a=h[v-12:v+13,u-12:u+13]; b=l[v-12:v+13,u-12:u+13]
   row=dict(engine=engine,case=n,tone=c['tone'],scale=c['scale'],panel=i,nominal_emission=level*c['scale'] if c['emission'] else 0,hdr=float(a.mean()),rgb=float(b.mean()),hdr_std=float(a.std()),rgb_std=float(b.std()),hdr_channels=a.mean(axis=(0,1)).tolist(),rgb_channels=b.mean(axis=(0,1)).tolist(),stable=True)
   if engine=='isaac':
    st=stability['HdrColor'][i]; lt=stability['LdrColor'][i]; row['stable']=bool(st['relative_mean_drift']<=.02 and lt['mae']/255<=.01); row['stability']=dict(hdr=st,ldr=lt)
   rows.append(row)
(out/'panel_rows.json').write_text(json.dumps(rows,indent=2,allow_nan=False))
# Measured HDR overlap, nearest independent samples only; no fitting or extrapolation.
matched=[]
for tone in ('linear','aces'):
 a=[r for r in rows if r['engine']=='isaac' and r['tone']==tone and r['case'] not in ('dark','gamma_off','repeat_aces') and r['stable'] and r['hdr']>1e-6]; b=[r for r in rows if r['engine']=='mujoco' and r['tone']==tone and r['case'] not in ('dark','repeat_aces') and r['hdr']>1e-6]
 for x in a:
  if not b: continue
  y=min(b,key=lambda z:abs(z['hdr']-x['hdr'])); delta=abs(y['hdr']-x['hdr'])/x['hdr']
  if delta<=.02: matched.append(dict(tone=tone,isaac=x,mujoco=y,hdr_relative_difference=delta,rgb_absolute_difference=abs(x['rgb']-y['rgb'])))
# Interpolation is a separate diagnostic, only within overlapping measured support; no model selected.
interp=[]
for tone in ('linear','aces'):
 curves={}
 for engine in ('isaac','mujoco'):
  r=[z for z in rows if z['engine']==engine and z['tone']==tone and z['case'] not in ('dark','gamma_off','repeat_aces') and z['stable'] and z['hdr']>1e-6]; r.sort(key=lambda z:z['hdr']); curves[engine]=r
 a,b=curves.values()
 if len(a)<2 or len(b)<2: continue
 lo=max(a[0]['hdr'],b[0]['hdr']); hi=min(a[-1]['hdr'],b[-1]['hdr'])
 for x in (.01,.02,.05,.1,.2,.3,.5,.8,1.,1.5,2.):
  if not lo<=x<=hi: continue
  rec={'tone':tone,'hdr':x}
  for engine,r in curves.items(): rec[engine]=float(np.interp(x,[z['hdr'] for z in r],[z['rgb'] for z in r]))
  rec['rgb_absolute_difference']=abs(rec['isaac']-rec['mujoco']); interp.append(rec)
repeat=[]
for engine in ('isaac','mujoco'):
 for i in range(len(XS)):
  a=next(z for z in rows if z['engine']==engine and z['case']=='aces_1' and z['panel']==i); b=next(z for z in rows if z['engine']==engine and z['case']=='repeat_aces' and z['panel']==i); repeat.append(dict(engine=engine,panel=i,hdr_relative=abs(a['hdr']-b['hdr'])/max(a['hdr'],1e-8),rgb_absolute=abs(a['rgb']-b['rgb'])))
summary=dict(scope='synthetic neutral emissive panels; not A0509 camera or physical radiance certification',panel_rows=len(rows),matched_count=len(matched),matched_by_tone={t:sum(x['tone']==t for x in matched) for t in ('linear','aces')},unstable_rows=sum(not r['stable'] for r in rows),dark_panels=[r for r in rows if r['case']=='dark'],repeat=repeat,matched=matched,interpolated=interp,approved_for_physics_alignment=False,physical_hdr_equivalence=False,final_tone_mapping_identified=False)
(out/'tone_summary.json').write_text(json.dumps(summary,indent=2,allow_nan=False)); print(json.dumps({k:v for k,v in summary.items() if k not in ('matched','interpolated','dark_panels','repeat')},indent=2))
