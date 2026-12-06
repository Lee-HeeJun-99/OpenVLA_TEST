import sys,json,hashlib,csv
from pathlib import Path
from collections import Counter
import numpy as np
import mujoco as mj
ref,out=map(Path,sys.argv[1:]); rows=[]; details=[]; all_errors={}; offsets=[(0.5,0.5),(0.,0.),(1.,1.),(0.,0.5),(1.,0.5),(0.5,0.),(0.5,1.)]
assert (ref/'exit_code.txt').read_text().strip()=='0'
assert len(list(ref.glob('fresh/*/*_depth_rays.npz')))==18
manifest=json.loads((ref/'fresh_capture.json').read_text()); assert len(manifest)==9
for entry in manifest:
 folder=ref/'fresh'/(entry['task']+'_'+entry['phase']); assert entry['physics_ticks']==0
 model=mj.MjModel.from_xml_path(str(folder/'state.xml')); data=mj.MjData(model)
 key=mj.mj_name2id(model,mj.mjtObj.mjOBJ_KEY,'home'); assert key>=0
 mj.mj_resetDataKeyframe(model,data,key); mj.mj_forward(model,data)
 for cam,view in entry['views'].items():
  f=folder/(cam+'_depth_rays.npz'); a=np.load(f); xy=a['pixels']; src=a['isaac_depth']; old=a['mujoco_ray_depth']; assert len(xy)==3600
  depthpath=ref/view['depth_file']; assert hashlib.sha256(depthpath.read_bytes()).hexdigest()==view['depth_sha256']; depth=np.load(depthpath)['depth']
  cid=mj.mj_name2id(model,mj.mjtObj.mjOBJ_CAMERA,cam); assert cid>=0
  focal=360/np.tan(np.deg2rad(model.cam_fovy[cid])/2); R=data.cam_xmat[cid].reshape(3,3); P=data.cam_xpos[cid].copy(); near,far=view['clipping_range']; groups=np.array([1,1,1,0,0,0],np.uint8)
  def rays(points,offset):
   uv=points.astype(float)+offset; local=np.column_stack(((uv[:,0]-640)/focal,-(uv[:,1]-360)/focal,-np.ones(len(uv)))); norms=np.linalg.norm(local,axis=1); directions=(local/norms[:,None])@R.T; pred=np.full(len(uv),np.nan); gids=np.full(len(uv),-1,np.int32)
   for i,(direction,norm) in enumerate(zip(directions,norms)):
    gid=np.array([-1],np.int32); d=mj.mj_ray(model,data,np.ascontiguousarray(P+direction*near*norm),np.ascontiguousarray(direction),groups,True,-1,gid)
    if d>=0 and (z:=(d+near*norm)/norm)<=far: pred[i]=z; gids[i]=gid[0]
   return pred,gids
  for offset in offsets:
   pred,gids=rays(xy,offset); valid=np.isfinite(pred)&np.isfinite(src)&(src>0); e=np.abs(pred[valid]-src[valid])*1000; all_errors.setdefault(str(offset),[]).append(e)
   if offset==(.5,.5):
    assert np.array_equal(np.isfinite(pred),np.isfinite(old)); assert np.allclose(pred,old,rtol=0,atol=1e-8,equal_nan=True); assert np.array_equal(gids,a['geom_id'])
    for i in np.where(valid & (np.abs(pred-src)>.1))[0]:
     x,y=map(int,xy[i]); gid=int(gids[i]); name=mj.mj_id2name(model,mj.mjtObj.mjOBJ_GEOM,gid); rec=dict(pose=folder.name,camera=cam,x=x,y=y,geom=name,isaac_mm=float(src[i]*1000),ray_mm=float(pred[i]*1000),error_mm=float(abs(pred[i]-src[i])*1000))
     for rad in (1,2,4,8):
      xx,yy=np.meshgrid(np.arange(max(0,x-rad),min(1280,x+rad+1)),np.arange(max(0,y-rad),min(720,y+rad+1))); pts=np.column_stack((xx.ravel(),yy.ravel())); window=depth[yy,xx].ravel(); good=np.isfinite(window)&(window>0); rr,gg=rays(pts,(.5,.5)); vg=np.isfinite(rr)
      rec[f'isaac_neighbor_min_mm_r{rad}']=float(np.min(abs(window[good]-pred[i]))*1000) if good.any() else None
      rec[f'ray_neighbor_min_mm_r{rad}']=float(np.min(abs(rr[vg]-src[i]))*1000) if vg.any() else None
     details.append(rec)
   rows.append(dict(pose=folder.name,camera=cam,offset=offset,valid=int(valid.sum()),mae_mm=float(e.mean()),above_100mm=int((e>100).sum())))
  print(folder.name,cam,'baseline reproduced',flush=True)
summary={}
for k,arrays in all_errors.items():
 e=np.concatenate(arrays); summary[k]=dict(valid=len(e),mae_mm=float(e.mean()),median_mm=float(np.median(e)),p95_mm=float(np.percentile(e,95)),p99_mm=float(np.percentile(e,99)),max_mm=float(e.max()),above_100mm=int((e>100).sum()),above_1000mm=int((e>1000).sum()))
(out/'boundary_summary.json').write_text(json.dumps(dict(offsets=summary,baseline_outliers_by_geometry=dict(Counter(r['geom'] for r in details)),rows=rows,approved_for_physics_alignment=False,scope='diagnostic only; no selected offset applied; nearby depth is not pixel correspondence; no Filament buffer comparison'),indent=2,allow_nan=False))
(out/'outliers.json').write_text(json.dumps(details,indent=2,allow_nan=False))
if details:
 with (out/'outliers.csv').open('w',newline='') as f:
  w=csv.DictWriter(f,fieldnames=list(details[0])); w.writeheader(); w.writerows(details)
print(json.dumps(summary,indent=2))
