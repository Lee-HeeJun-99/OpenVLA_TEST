"""Recompute archived HDR pairs; no claim of physical radiometric equivalence."""
import os,json,hashlib
from pathlib import Path
import numpy as np
r=Path(os.environ['REF']); out=Path(os.environ['ROOT']); sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
rows=json.loads((r/'paired_hdr.json').read_text()); stable={(x['task'],x['phase']) for x in json.loads((r/'paired_rgb.json').read_text())['rows'] if x['capture_quality']['stable_window_pass']}; assert len(stable)==8
results=[]
for x in rows:
 a,b=(r/x[k] for k in ('source_hdr','mj_hdr')); assert sha(a)==x['source_hdr_sha256'] and sha(b)==x['mj_hdr_sha256']
 with np.load(a,allow_pickle=False) as z: A=z['data']
 with np.load(b,allow_pickle=False) as z: B=z['data']
 assert A.shape==B.shape==(720,1280,4) and A.dtype.kind==B.dtype.kind=='f'
 A=A[:,:,:3].astype(np.float32); B=B[:,:,:3].astype(np.float32); assert np.isfinite(A).all() and np.isfinite(B).all()
 mae=float(np.abs(A-B).mean()); assert abs(mae-x['hdr_mae'])<2e-6
 q=(1,50,95,99); results.append(dict(task=x['task'],phase=x['phase'],stable=(x['task'],x['phase']) in stable,mae=mae,source_mean=float(A.mean()),mj_mean=float(B.mean()),relative_mae=mae/max(float(np.abs(A).mean()),1e-12),source_quantiles=np.percentile(A,q).tolist(),mj_quantiles=np.percentile(B,q).tolist(),source_above_one=float((A>1).mean()),mj_above_one=float((B>1).mean()),exact_timestamp_match=x['source_hdr_exact_timestamp_match']))
sel=[x for x in results if x['stable']]; assert len(sel)==8
report=dict(pairs=len(results),stable_pairs=len(sel),mean_stable_mae=float(np.mean([x['mae'] for x in sel])),mean_stable_relative_mae=float(np.mean([x['relative_mae'] for x in sel])),rows=results,scope='Archived Tint left-camera HDR only; not new captures; no absolute unit or timestamp equivalence.')
(out/'hdr_archive_audit.json').write_text(json.dumps(report,indent=2)); print(json.dumps(report,indent=2))
