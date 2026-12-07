import os,json,hashlib,subprocess
from pathlib import Path
import numpy as np
from PIL import Image
out=Path(os.environ['OUT']); ref=Path(os.environ['REF']); cam='left_Camera'; rows=[]
load=lambda p:json.loads(p.read_text()); old={(x['task'],x['phase']):x for x in load(ref/'manifest.json')}; th=load(ref/'thresholds.json')['thresholds']
def rgb(p):
    a=np.asarray(Image.open(p).convert('RGB')); assert a.shape==(720,1280,3); return a
def mae(a,b):return float(np.abs(a.astype(np.float64)-b).mean())
def metrics(a):
    return dict(mean=float(a.mean()),max=float(a.max()),min=float(a.min()),above_one_fraction=float((a>1).mean()))
def render(xml,dest,float_mode):
    env=dict(os.environ); env.pop('S2S_FLOAT_TARGET',None)
    if float_mode: env['S2S_FLOAT_TARGET']='1'
    with Path(str(dest)+'.log').open('w') as f: subprocess.run([os.environ['RENDER'],str(xml),str(dest),'--backend=filament','--camera='+cam,'--width=1280','--height=720','--key=home','--steps=0','--geomgroup=111000'],env=env,stdout=f,stderr=subprocess.STDOUT,check=True,timeout=180)
    s=Path(str(dest)+'.log').read_text(errors='replace'); assert 'S2S_CAMERA aperture=5 shutter=0.02 iso=100' in s and 'missing required attributes' not in s and 'S2S_DITHER_EFFECTIVE=0 TAA=0' in s
for x in load(out/'fresh_capture.json'):
    k=x['task'],x['phase']; prev=old[k]; name='_'.join(k); folder=out/'fresh'/name; oldfolder=ref/'fresh'/name; v=x['views'][cam]; a_raw=rgb(out/v['image']); a=np.load(folder/'LdrColor.npz')['data']; assert a.dtype==np.uint8 and a.shape==(720,1280,4); a=np.ascontiguousarray(a[:,:,:3]); prior=rgb(ref/prev['view']['image']); b0=rgb(oldfolder/(cam+'_mj.png'))
    assert hashlib.sha256(a_raw.tobytes()).hexdigest()==v['sha256'] and hashlib.sha256(prior.tobytes()).hexdigest()==prev['view']['sha256']
    # Compare the actual source state with the archived XML source state before replay.
    assert np.allclose(x['state']['qpos'],prev['state']['qpos'],atol=1e-5,rtol=0)
    for n,m in x['state']['matrices'].items(): assert np.allclose(m,prev['state']['matrices'][n],atol=1e-5,rtol=0),(name,n)
    for n,m in x['state']['objects'].items(): assert np.allclose(m[0],prev['state']['objects'][n][0],atol=1e-5,rtol=0) and abs(np.dot(m[1],prev['state']['objects'][n][1]))>=1-1e-5
    assert np.allclose(v['K'],prev['view']['K'],atol=1e-5,rtol=0)
    png=folder/'mj_rgb.png'; raw=folder/'mj_hdr.raw'; xml=oldfolder/'state.xml'; render(xml,png,False); b=rgb(png)
    r=dict(pose=name,reference_kind='LdrColor diagnostic only',rgb_annotator_repeat_mae=mae(a_raw,prior)/255,baseline_exact=bool(np.array_equal(b,b0)),isaac_rgb_repeat_mae=mae(a,prior)/255,rgb_mae=mae(a,b)/255,aov_errors=v['aov_errors']); rows.append(r)
    def save(): (out/'comparison.json').write_text(json.dumps(dict(rows=rows,approved_for_physics_alignment=False,physical_hdr_equivalence=False,production_rgb_annotator_equivalence=False),indent=2,allow_nan=False))
    save(); assert r['baseline_exact'], 'Rebuilt RGB baseline differs; HDR comparison blocked'
    assert r['isaac_rgb_repeat_mae']<=.02, 'Isaac LdrColor reference repeat differs'
    render(xml,raw,True); assert raw.stat().st_size==720*1280*4*4 and raw.open('rb').read(8)!=b'\x89PNG\r\n\x1a\n','Invalid float output'
    h=np.fromfile(raw,np.float32).reshape(720,1280,4); assert np.isfinite(h).all(); np.savez_compressed(folder/'mj_hdr.npz',data=h); raw.unlink(); r['mj_hdr']=metrics(h[:,:,:3]); ip=folder/'HdrColor.npz'
    if ip.is_file():
        ih=np.load(ip)['data']; assert ih.shape[:2]==(720,1280) and ih.ndim==3 and ih.shape[2]>=3 and np.issubdtype(ih.dtype,np.floating)
        ih=ih[:,:,:3]; assert np.isfinite(ih).all(); r['isaac_hdr']=metrics(ih); r['hdr_mae_diagnostic']=mae(ih,h[:,:,:3]); r['hdr_relative_mae_diagnostic']=r['hdr_mae_diagnostic']/max(float(np.abs(ih).mean()),1e-12)
    else: r['hdr_status']='BLOCKED: Isaac HdrColor unavailable'
    save(); print(name,r,flush=True)
assert len(rows)==9
