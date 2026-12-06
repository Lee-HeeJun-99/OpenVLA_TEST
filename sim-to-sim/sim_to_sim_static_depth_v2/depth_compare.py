"""Diagnostic comparison: Isaac rendered axial depth vs MuJoCo visual-group geometric rays.
Not a Filament depth buffer or an approval gate. No dynamics or parameter changes.
"""
import os,json,hashlib,traceback
from pathlib import Path
import numpy as np
import mujoco as mj
import pair_poses as pp
root=Path(os.environ['OUT']); rows=[]
# Fixed grid, chosen before seeing the depth values. Keep both hit and miss evidence.
ys=np.arange(8,720,16); xs=np.arange(8,1280,16)
Y,X=np.meshgrid(ys,xs,indexing='ij'); pixels=np.column_stack((X.ravel(),Y.ravel()))
groups=np.array([1,1,1,0,0,0],dtype=np.uint8)
def stats(a):
    return dict(mean=float(a.mean()),median=float(np.median(a)),p95=float(np.quantile(a,.95)),max=float(a.max())) if a.size else None
for entry in pp.read(root/'fresh_capture.json'):
    folder=root/'fresh'/(entry['task']+'_'+entry['phase']); model=mj.MjModel.from_xml_path(str(folder/'state.xml')); data=mj.MjData(model)
    key=mj.mj_name2id(model,mj.mjtObj.mjOBJ_KEY,'home'); assert key>=0
    mj.mj_resetDataKeyframe(model,data,key); mj.mj_forward(model,data)
    for name,view in entry['views'].items():
        row=dict(task=entry['task'],phase=entry['phase'],camera=name); rows.append(row)
        try:
            path=root/view['depth_file']; assert hashlib.sha256(path.read_bytes()).hexdigest()==view['depth_sha256']
            with np.load(path) as f: depth=f['depth']; repeat=f['repeat']
            cam=mj.mj_name2id(model,mj.mjtObj.mjOBJ_CAMERA,name); assert cam>=0
            f=360/np.tan(np.deg2rad(model.cam_fovy[cam])/2); K=np.array([[f,0,640],[0,f,360],[0,0,1.]])
            R=data.cam_xmat[cam].reshape(3,3); P=data.cam_xpos[cam].copy()
            near,far=view['clipping_range']; uv=pixels.astype(float)+.5
            local=np.column_stack(((uv[:,0]-640)/f,-(uv[:,1]-360)/f,-np.ones(len(uv))))
            norms=np.linalg.norm(local,axis=1); directions=(local/norms[:,None])@R.T
            pred=np.full(len(uv),np.nan); ids=np.full(len(uv),-1,dtype=np.int32)
            for i,(direction,norm) in enumerate(zip(directions,norms)):
                # Start at the near plane. Ray parameter is Euclidean distance, convert to axial depth.
                geomid=np.array([-1],dtype=np.int32); offset=near*norm
                dist=mj.mj_ray(model,data,np.ascontiguousarray(P+direction*offset),np.ascontiguousarray(direction),groups,True,-1,geomid)
                if dist>=0 and (z:=(dist+offset)/norm)<=far: pred[i]=z; ids[i]=geomid[0]
            src=depth[Y,X].ravel(); rep=repeat[Y,X].ravel(); av=np.isfinite(src)&(src>0)&(src>=near)&(src<=far); bv=np.isfinite(pred); both=av&bv; rv=av&np.isfinite(rep)&(rep>0)
            err=np.abs(src[both]-pred[both]); per={}
            for gid in np.unique(ids[both]):
                mask=both&(ids==gid); nm=mj.mj_id2name(model,mj.mjtObj.mjOBJ_GEOM,int(gid)) or str(gid); per[nm]=dict(body=mj.mj_id2name(model,mj.mjtObj.mjOBJ_BODY,int(model.geom_bodyid[gid])),count=int(mask.sum()),abs_error_m=stats(np.abs(src[mask]-pred[mask])))
            np.savez_compressed(folder/(name+'_depth_rays.npz'),pixels=pixels,isaac_depth=src,mujoco_ray_depth=pred,geom_id=ids,isaac_valid=av,mujoco_valid=bv)
            row.update(samples=len(src),isaac_valid=int(av.sum()),mujoco_valid=int(bv.sum()),both_valid=int(both.sum()),isaac_only=int((av&~bv).sum()),mujoco_only=int((bv&~av).sum()),both_invalid=int((~av&~bv).sum()),abs_error_m=stats(err),signed_mean_m=float((pred[both]-src[both]).mean()) if both.any() else None,repeat_error_m=stats(np.abs(src[rv]-rep[rv])),source_K=view['K'],ray_K=K.tolist(),K_max_abs_px=float(np.max(np.abs(K-np.array(view['K'])))),marker_depth_proof=view['freshness_proof'],by_geom=per)
            assert both.any(), 'No comparable depth samples'
            row['diagnostic_counts_above_m']={str(t):int((err>t).sum()) for t in (.001,.002,.01,.1,1.)}
        except Exception as exc: row.update(error=repr(exc),traceback=traceback.format_exc())
        (root/'depth_summary.json').write_text(json.dumps(dict(rows=rows,scope='Isaac rendered axial depth versus MuJoCo visual-group geometric rays; not Filament depth, no clipping/distortion approval, no depth acceptance threshold defined',approved_for_physics_alignment=False),indent=2,allow_nan=False)); print(row['task'],row['phase'],name,row.get('abs_error_m'),row.get('error',''),flush=True)
assert len(rows)==18 and all('error' not in r for r in rows)
