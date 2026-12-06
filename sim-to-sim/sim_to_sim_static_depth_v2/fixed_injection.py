import os as _os, json as _json, hashlib as _hash
from pathlib import Path as _Path
from pxr import Usd as _Usd, UsdGeom as _UG
from PIL import Image as _Image
import omni.physx as _px
import omni.physics.tensors as _pt
import omni.replicator.core as _rep
from pxr import Gf as _Gf, UsdPhysics as _UP
_o=_Path(_os.environ['RESPONSE_DIR']); _requests=_json.loads((_o/'requested.json').read_text()); _results=[]
_names=[f'joint_{i}' for i in range(1,7)]+['gripper_joint_1','gripper_joint_2']
_ix=np.array([list(robot.dof_names).index(n) for n in _names],dtype=np.int64)
_cubes={'red':'Cube_7cm','yellow':'YellowCube','blue':'BlueCube'}
_map={str(getattr(c,'prim_path',getattr(c,'_prim_path',''))):c for c in cameras.values()}
_cp={n:'/World/a0509/link_6/tool0/'+n for n in ('left_Camera','right_Camera')}
assert all(p in _map for p in _cp.values()),list(_map)
_paths={}
for _n in ['base']+[f'link_{i}' for i in range(1,7)]+['tool1_1','tool1_2','tool0','Top','LegFrontLeft','LegFrontRight','LegBackLeft','LegBackRight']:
    _found=[str(p.GetPath()) for p in stage.Traverse() if p.GetName()==_n and (_n in ('Top','LegFrontLeft','LegFrontRight','LegBackLeft','LegBackRight') or str(p.GetPath()).startswith('/World/a0509/'))]
    assert len(_found)==1,(_n,_found); _paths[_n]=_found[0]
_paths.update(_cp)
def _matrix(p): return np.asarray(_UG.XformCache(_Usd.TimeCode.Default()).GetLocalToWorldTransform(stage.GetPrimAtPath(p))).T.tolist()
def _state():
    return dict(qpos=np.asarray(robot.get_joint_positions())[_ix].tolist(),qvel=np.asarray(robot.get_joint_velocities())[_ix].tolist(),objects={n:[np.asarray(x).tolist() for x in runtime.target_cubes[c].get_world_pose()] for c,n in _cubes.items()},matrices={n:_matrix(p) for n,p in _paths.items()})
# Separate object USD state from wrapper readback. Preserve original authored scale.
_object_paths={}
_object_stretch={}
_object_ops={}
_object_log=[]
for _c,_n in _cubes.items():
    _matches=[str(p.GetPath()) for p in stage.Traverse() if p.GetName()==_n and p.HasAPI(_UP.RigidBodyAPI)]
    assert len(_matches)==1, ('Ambiguous cube rigid body',_n,_matches)
    _object_paths[_n]=_matches[0]
    _orig=np.asarray(_matrix(_matches[0]))
    _u,_sv0,_vh=np.linalg.svd(_orig[:3,:3]); assert np.linalg.det(_u@_vh)>0 and np.min(_sv0)>0
    _object_stretch[_n]=_vh.T@np.diag(_sv0)@_vh

def _object_bridge(req):
    rec=dict(task=req['task'],phase=req['phase'],objects={}); _object_log.append(rec)
    for c,n in _cubes.items():
        p,q=req['state']['objects'][n]; q=np.asarray(q,dtype=float); q=q/np.linalg.norm(q)
        desired=_tensor_matrix(np.r_[p,q[1:],q[0]])
        desired[:3,:3]=desired[:3,:3]@_object_stretch[n]
        prim=stage.GetPrimAtPath(_object_paths[n]); xf=_UG.Xformable(prim); before=np.asarray(_matrix(_object_paths[n]))
        with _Usd.EditContext(stage,stage.GetSessionLayer()):
            if n not in _object_ops:
                assert not prim.HasAttribute('xformOp:transform:s2sObjectBridge')
                _object_ops[n]=xf.AddTransformOp(_UG.XformOp.PrecisionDouble,'s2sObjectBridge')
            op=_object_ops[n]; reset=xf.GetResetXformStack(); xf.SetXformOpOrder([op],reset)
            parent=np.eye(4) if reset else np.asarray(_UG.XformCache(_Usd.TimeCode.Default()).GetLocalToWorldTransform(prim.GetParent())).T
            local=np.linalg.solve(parent,desired); op.Set(_Gf.Matrix4d(*local.T.flatten().tolist()))
        actual=np.asarray(_matrix(_object_paths[n])); rec['objects'][n]=dict(path=_object_paths[n],before=before.tolist(),target=desired.tolist(),after=actual.tolist(),before_position_error_mm=float(np.linalg.norm(before[:3,3]-desired[:3,3])*1000),after_matrix_error=float(np.max(np.abs(actual-desired))))
        (_o/'object_bridge.json').write_text(_json.dumps(_object_log,indent=2,allow_nan=False))
        assert rec['objects'][n]['after_matrix_error']<=1e-6, ('Cube bridge mismatch',n)

def _check_object_bridge(label):
    for n,r in _object_log[-1]['objects'].items():
        a=np.asarray(_matrix(_object_paths[n])); r[label]=float(np.max(np.abs(a-np.asarray(r['target']))))
    (_o/'object_bridge.json').write_text(_json.dumps(_object_log,indent=2,allow_nan=False))
    assert all(r[label]<=1e-6 for r in _object_log[-1]['objects'].values()), ('Cube USD changed',label)

_ticks=[]; _sub=_px.get_physx_interface().subscribe_physics_step_events(lambda dt:_ticks.append(float(dt)))
timeline.pause(); _t=float(timeline.get_current_time()); _initial=_state()
_ann={}; _depth_ann={}; _diag=[]
# Synchronize existing PhysX state to render/cache and USD, without integration.
_sync_log=[]
_phys=_px.get_physx_interface()
_sv=_pt.create_simulation_view('numpy')
_sv.set_subspace_roots('/')
# Discover USD articulation roots and use the original runtime robot path first.
_robot_path=str(getattr(robot,'prim_path',getattr(robot,'_prim_path','/World/a0509/base')))
_roots=[str(p.GetPath()) for p in stage.Traverse() if p.HasAPI(_UP.ArticulationRootAPI) and str(p.GetPath()).startswith('/World/a0509')]
_candidates=list(dict.fromkeys([_robot_path,'/World/a0509/base']+_roots))
_view_log=dict(robot_path=_robot_path,usd_articulation_roots=_roots,candidates=_candidates,attempts=[])
def _save_view(): (_o/'articulation_view.json').write_text(_json.dumps(_view_log,indent=2))
_save_view(); _av=None
for _candidate in _candidates:
    _attempt=dict(path=_candidate); _view_log['attempts'].append(_attempt); _save_view()
    try:
        _trial=_sv.create_articulation_view(_candidate)
        _attempt['count']=int(_trial.count)
        if _attempt['count']!=1: raise RuntimeError('Expected exactly one articulation')
        _trial_q=np.asarray(_trial.get_dof_positions())
        _robot_q=np.asarray(robot.get_joint_positions())
        _attempt['dof_shape']=list(_trial_q.shape)
        if _trial_q.shape!=(1,len(_robot_q)) or not np.allclose(_trial_q[0],_robot_q,atol=1e-6,rtol=0): raise RuntimeError('Tensor view does not match existing robot DOF state')
        _av=_trial; _view_log['selected']=_candidate; _save_view(); break
    except Exception as _exc:
        _attempt['error']=repr(_exc); _save_view()
assert _av is not None, 'No verified articulation view; see articulation_view.json'
assert len(_ticks)==0 and abs(float(timeline.get_current_time())-_t)<1e-9, 'View initialization advanced physics'
_kin_log=[]
# Explicit USD session-layer bridge, using only Isaac tensor poses.
_bridge_log=[]
_link_names=list(_av.shared_metatype.link_names)
_expected=['base']+[f'link_{i}' for i in range(1,7)]+['tool1_1','tool1_2']
assert len(_link_names)==len(_expected) and set(_link_names)==set(_expected), ('Unexpected tensor link names',_link_names)
assert list(_av.shared_metatype.dof_names)==list(robot.dof_names), 'Tensor/wrapper DOF ordering mismatch'
assert abs(_UG.GetStageMetersPerUnit(stage)-1.)<1e-9, 'Unexpected USD length units'
def _tensor_matrix(pose):
    a=np.asarray(pose,dtype=float); assert a.shape==(7,) and np.isfinite(a).all()
    q=a[3:]; assert abs(np.linalg.norm(q)-1)<1e-5; q=q/np.linalg.norm(q)
    x,y,z,w=q
    m=np.eye(4); m[:3,:3]=[[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],[2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],[2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]]; m[:3,3]=a[:3]; return m
# Ensure the tensor's named body frames really correspond to the original USD frames.
_initial_links=np.asarray(_av.get_link_transforms())[0]
_initial_metrics={}
for _i,_n in enumerate(_link_names):
    _a=_tensor_matrix(_initial_links[_i]); _b=np.asarray(_matrix(_paths[_n])); _initial_metrics[_n]=dict(position_mm=float(np.linalg.norm(_a[:3,3]-_b[:3,3])*1000),rotation_deg=float(np.degrees(np.arccos(np.clip((np.trace(_a[:3,:3].T@_b[:3,:3])-1)/2,-1,1)))))
(_o/'bridge_mapping.json').write_text(_json.dumps(dict(link_names=_link_names,initial_metrics=_initial_metrics),indent=2))
assert all(v['position_mm']<=2 and v['rotation_deg']<=.1 for v in _initial_metrics.values()), 'Tensor/USD body frame mapping not verified'
_bridge_ops={}
def _bridge(links):
    desired={n:_tensor_matrix(links[0,i]) for i,n in enumerate(_link_names)}
    rec=dict(targets={n:m.tolist() for n,m in desired.items()},metrics={}); _bridge_log.append(rec)
    with _Usd.EditContext(stage,stage.GetSessionLayer()):
        for n in sorted(desired,key=lambda n:_paths[n].count('/')):
            prim=stage.GetPrimAtPath(_paths[n]); xf=_UG.Xformable(prim)
            assert xf, ('Non-transformable link',n)
            # Replace only the session-layer xform order; keep all original authored ops intact.
            if n not in _bridge_ops:
                assert not prim.HasAttribute('xformOp:transform:s2sStaticBridge'), ('Unexpected existing bridge',n)
                _bridge_ops[n]=xf.AddTransformOp(_UG.XformOp.PrecisionDouble,'s2sStaticBridge')
            op=_bridge_ops[n]; reset=xf.GetResetXformStack(); xf.SetXformOpOrder([op],reset)
            parent=np.eye(4) if reset else np.asarray(_UG.XformCache(_Usd.TimeCode.Default()).GetLocalToWorldTransform(prim.GetParent())).T
            local=np.linalg.solve(parent,desired[n]); op.Set(_Gf.Matrix4d(*local.T.flatten().tolist()))
    for n,m in desired.items():
        actual=np.asarray(_matrix(_paths[n])); rec['metrics'][n]=float(np.max(np.abs(actual-m)))
    (_o/'usd_bridge.json').write_text(_json.dumps(_bridge_log,indent=2,allow_nan=False))
    assert max(rec['metrics'].values())<=1e-6, 'Explicit USD session transform mismatch'

def _sync_state(requested):
    _before_links=np.asarray(_av.get_link_transforms()).copy()
    _before_q=np.asarray(_av.get_dof_positions()).copy()
    _entry=dict(api_available=callable(getattr(_sv,'update_articulations_kinematic',None)), before_links=_before_links.tolist(), before_q=_before_q.tolist(),physics_ticks=len(_ticks))
    _kin_log.append(_entry)
    def _save_kin(): (_o/'kinematic_sync.json').write_text(_json.dumps(_kin_log,indent=2,allow_nan=False))
    _save_kin()
    assert _entry['api_available'], 'Tensor kinematic refresh API unavailable in installed version'
    # Set all DOFs on the same tensor view that owns the refresh call.
    _target=_before_q.copy().astype(np.float32)
    _target[0,_ix]=np.asarray(requested,dtype=np.float32)
    _indices=np.array([0],dtype=np.int32)
    _entry['requested_tensor_q']=_target.tolist(); _save_kin()
    _av.set_dof_positions(np.ascontiguousarray(_target),_indices)
    _av.set_dof_velocities(np.zeros_like(_target),_indices)
    _entry['direct_set_q']=np.asarray(_av.get_dof_positions()).tolist()
    _entry['direct_set_links']=np.asarray(_av.get_link_transforms()).tolist(); _save_kin()
    assert np.allclose(_entry['direct_set_q'],_target,atol=1e-6,rtol=0), 'Direct tensor DOF readback mismatch'
    _sv.update_articulations_kinematic()
    _after_links=np.asarray(_av.get_link_transforms()).copy()
    _entry.update(after_links=_after_links.tolist(),after_q=np.asarray(_av.get_dof_positions()).tolist(),tensor_max_delta=float(np.max(np.abs(_after_links-_before_links))))
    _save_kin()
    assert np.allclose(np.asarray(_av.get_dof_positions()),_target,atol=1e-6,rtol=0), 'Post-refresh DOF mismatch'
    _bridge(_after_links)
    assert len(_ticks)==0 and abs(float(timeline.get_current_time())-_t)<1e-9, 'Transform synchronization advanced physics'
def _pose_error(a,b):
    a=np.asarray(a); b=np.asarray(b)
    return float(np.linalg.norm(a[:3,3]-b[:3,3])*1000),float(np.degrees(np.arccos(np.clip((np.trace(a[:3,:3].T@b[:3,:3])-1)/2,-1,1))))
def _sync_record(req,before,after):
    names=['base']+[f'link_{i}' for i in range(1,7)]+['tool0','tool1_1','tool1_2','left_Camera','right_Camera']
    archived=req['state']['matrices']; metrics={}
    for n in names:
        pos,rot=_pose_error(after['matrices'][n],archived[n])
        change=float(np.max(np.abs(np.asarray(after['matrices'][n])-np.asarray(before['matrices'][n]))))
        metrics[n]=dict(archive_position_mm=pos,archive_rotation_deg=rot,transform_delta=change)
    rec=dict(task=req['task'],phase=req['phase'],archived_stable=req['archived_stable'],metrics=metrics,physics_ticks=len(_ticks),qpos=after['qpos'])
    _sync_log.append(rec); (_o/'transform_sync.json').write_text(_json.dumps(_sync_log,indent=2,allow_nan=False))
    if req['archived_stable']:
        assert all(v['archive_position_mm']<=2 and v['archive_rotation_deg']<=.1 for v in metrics.values()), ('USD transform does not match stable archived pose',rec)
    # Red Close archive is not a stable reference; independent cross-engine FK is required in compare.py.
    if len(_sync_log)>1:
        prev=_sync_log[-2]
        if np.max(np.abs(np.asarray(prev['qpos'][:6])-np.asarray(after['qpos'][:6])))>1e-3:
            assert any(metrics[n]['transform_delta']>1e-5 for n in ['tool0','left_Camera','right_Camera','link_3','link_4','link_5','link_6']), 'Changed arm state but no propagated transform'

_marker='/World/S2SFixedCaptureDiagnosticMarker'
assert not stage.GetPrimAtPath(_marker).IsValid()
with _Usd.EditContext(stage,stage.GetSessionLayer()):
    _sphere=_UG.Sphere.Define(stage,_marker); _sphere.CreateRadiusAttr(.008); _sphere.CreateDisplayColorAttr([_Gf.Vec3f(1.,0.,1.)]); _op=_UG.Xformable(_sphere).AddTranslateOp(); _sphere.MakeInvisible()
def _render():
    _rep.orchestrator.step(rt_subframes=4,delta_time=0.0,pause_timeline=True)
    assert len(_ticks)==0 and abs(float(timeline.get_current_time())-_t)<1e-9, ('Physics/time advanced',len(_ticks),float(timeline.get_current_time()),_t)
def _rgb(n):
    a=np.asarray(_ann[n].get_data()); assert a.dtype==np.uint8 and a.ndim==3 and a.shape[:2]==(720,1280) and a.shape[2]>=3, (n,a.shape,a.dtype)
    return np.ascontiguousarray(a[:,:,:3]).copy()
def _depth(n):
    raw=_depth_ann[n].get_data()
    if isinstance(raw,dict): raw=raw['data']
    a=np.asarray(raw).copy()
    if a.shape==(720,1280,1): a=a[:,:,0]
    assert a.shape==(720,1280) and np.issubdtype(a.dtype,np.floating), (n,a.shape,a.dtype)
    return np.ascontiguousarray(a,dtype=np.float32)
def _log(): (_o/'capture_diagnostics.json').write_text(_json.dumps(_diag,indent=2,allow_nan=False))
try:
    for _n,_p in _cp.items():
        _products=[]
        for _prim in stage.Traverse():
            if _prim.GetTypeName()=='RenderProduct':
                _rel=_prim.GetRelationship('camera')
                if _rel and str(_p) in [str(x) for x in _rel.GetTargets()]:
                    _res=_prim.GetAttribute('resolution').Get()
                    if _res is not None and tuple(_res)==(1280,720): _products.append(str(_prim.GetPath()))
        # Prefer the product owned by the original camera wrapper; otherwise require uniqueness.
        _c=_map[_p]; _rp=getattr(_c,'_render_product_path',None)
        if callable(getattr(_c,'get_render_product_path',None)): _rp=_c.get_render_product_path()
        _rp=str(_rp)
        if _rp not in _products:
            assert len(_products)==1, (_n,'Ambiguous render products',_products,_rp)
            _rp=_products[0]
        _ann[_n]=_rep.AnnotatorRegistry.get_annotator('rgb'); _ann[_n].attach([_rp]); _depth_ann[_n]=_rep.AnnotatorRegistry.get_annotator('distance_to_image_plane'); _depth_ann[_n].attach([_rp]); _diag.append(dict(camera=_n,product=_rp)); _log()
    for _req in _requests:
        _before=_state(); _s=_req['state']; _dir=_o/'fresh'/(_req['task']+'_'+_req['phase']); _dir.mkdir(parents=True)
        for _c,_n in _cubes.items():
            _p,_q=_s['objects'][_n]; runtime.target_cubes[_c].set_world_pose(position=np.asarray(_p),orientation=np.asarray(_q))
        _sync_state(_s['qpos']); _object_bridge(_req); _render(); _check_object_bridge('after_render_error'); _pre=_state(); assert all(np.max(np.abs(np.asarray(_pre['matrices'][n])-np.asarray(m)))<=1e-6 for n,m in _bridge_log[-1]['targets'].items()), 'Renderer update overwrote USD bridge'; _sync_record(_req,_before,_pre); _clean={n:_rgb(n) for n in _cp}; _proof={}
        for _n,_p in _cp.items():
            _K=np.asarray(_map[_p].get_intrinsics_matrix()); _u,_v=640,360
            _near,_far=map(float,_UG.Camera(stage.GetPrimAtPath(_p)).GetClippingRangeAttr().Get())
            # Try the original marker first, then nearer positions to isolate occlusion.
            # Each attempt has its own clean baseline and ON/OFF render evidence.
            _accepted=False
            for _z in dict.fromkeys([.25,max(.10,_near+.03),max(.075,_near+.02)]):
                if not _near+.008 < _z < _far-.008: continue
                _render(); _baseline=_rgb(_n); _baseline_depth=_depth(_n)
                _point=(np.asarray(_matrix(_p))@np.array([(_u-_K[0,2])*_z/_K[0,0],-(_v-_K[1,2])*_z/_K[1,1],-_z,1.]))[:3]
                with _Usd.EditContext(stage,stage.GetSessionLayer()): _op.Set(_Gf.Vec3d(*map(float,_point))); _sphere.MakeVisible()
                _render(); _marked=_rgb(_n); _marked_depth=_depth(_n)
                with _Usd.EditContext(stage,stage.GetSessionLayer()): _sphere.MakeInvisible()
                _render(); _after=_rgb(_n); _after_depth=_depth(_n)
                _delta=np.max(np.abs(_marked.astype(float)-_after.astype(float)),axis=2); _roi=_delta[300:420,580:700]; _base=np.max(np.abs(_baseline.astype(float)-_after.astype(float)),axis=2)
                _metric=dict(camera=_n,pose=_dir.name,marker_depth_m=_z,marker_world_position=_point.tolist(),clipping_range=[_near,_far],marker_changed_pixels=int((_roi>40).sum()),clean_repeat_mae=float(_base.mean()/255),clean_repeat_roi_mae=float(_base[300:420,580:700].mean()/255),physics_ticks=len(_ticks))
                _accepted=_metric['marker_changed_pixels']>=25 and _metric['clean_repeat_mae']<=.02 and _metric['clean_repeat_roi_mae']<=.02
                # Diagnostic depth proof: center patch of the sphere's front face should lie near z-radius.
                _patch=_marked_depth[357:364,637:644]; _valid=np.isfinite(_patch)&(_patch>0)
                _marker_z=float(np.median(_patch[_valid])) if _valid.any() else None
                _bp=_baseline_depth[357:364,637:644]; _ap=_after_depth[357:364,637:644]
                _back_valid=np.isfinite(_bp)&(_bp>0)&np.isfinite(_ap)&(_ap>0)
                _repeat=float(np.median(np.abs(_bp[_back_valid]-_ap[_back_valid]))) if _back_valid.any() else None
                _clear=np.isfinite(_ap)&(_ap>0)&np.isfinite(_patch)&(_patch>0)
                _changed=bool(np.any(_clear & (np.abs(_ap-_patch)>.005)) or np.any(np.isfinite(_patch)&(_patch>0)&~np.isfinite(_ap)))
                _metric.update(depth_marker_m=_marker_z,depth_expected_center_m=_z-.008,depth_marker_abs_error_m=abs(_marker_z-(_z-.008)) if _marker_z is not None else None,depth_clean_repeat_median_m=_repeat,depth_changed=_changed,depth_diagnostic_only=True)
                _metric['accepted']=bool(_accepted); _diag.append(_metric); _log()
                _tag=('_depth_%0.3f'%_z).replace('.','p')
                for _label,_img in [('baseline',_baseline),('marker',_marked),('clean',_after)]: _Image.fromarray(_img).save(_dir/(_n+_tag+'_'+_label+'.png'))
                if _accepted: break
            assert _accepted, ('Marker evidence insufficient at all tested depths',_n,_dir.name)
            _proof[_n]=_metric
        _render(); _final={n:_rgb(n) for n in _cp}; _depth_first={n:_depth(n) for n in _cp}; _render(); _depth_final={n:_depth(n) for n in _cp}; _final={n:_rgb(n) for n in _cp}
        _check_object_bridge('final_render_error'); _post=_state(); assert all(np.max(np.abs(np.asarray(_post['matrices'][n])-np.asarray(_pre['matrices'][n])))<=1e-6 for n in _paths), 'Transforms changed during capture'; assert len(_ticks)==0 and float(timeline.get_current_time())==_t,('Unexpected physics advancement',len(_ticks))
        assert np.max(np.abs(np.asarray(_post['qpos'])-np.asarray(_s['qpos'])))<=1e-5, 'Requested joint state not applied'
        assert np.max(np.abs(np.asarray(_pre['qpos'])-np.asarray(_post['qpos'])))<=1e-7, 'Joint state changed'
        for _n,(_p,_q) in _s['objects'].items():
            _pp,_qq=_post['objects'][_n]; assert np.linalg.norm(np.asarray(_pp)-_p)<=1e-5 and abs(np.dot(_qq,_q))>=1-1e-5,('Object pose mismatch',_n)
        _rec=dict(task=_req['task'],phase=_req['phase'],state=_post,physics_ticks=0,views={},archived_stable=_req['archived_stable'])
        for _n,_p in _cp.items():
            _cam=_map[_p]; _stamp=str(_cam.get_current_frame().get('rendering_frame')); _a=_final[_n]; assert np.abs(_a.astype(float)-_clean[_n].astype(float)).mean()/255<=.02, 'Final clean image differs'; assert _a.dtype==np.uint8 and _a.shape[:2]==(720,1280) and _a.shape[2]>=3
            _a=np.ascontiguousarray(_a[:,:,:3]); _fn=_dir/(_n+'.png'); _Image.fromarray(_a).save(_fn)
            _pr=stage.GetPrimAtPath(_p); _uc=_UG.Camera(_pr)
            _df=_depth_final[_n]; _d0=_depth_first[_n]; _valid=np.isfinite(_df)&(_df>0); _both=_valid&np.isfinite(_d0)&(_d0>0)
            assert _valid.any(), ('Empty depth',_n)
            _depth_path=_dir/(_n+'_depth.npz'); np.savez_compressed(_depth_path,depth=_df,repeat=_d0)
            _rec['views'][_n]=dict(depth_file=str(_depth_path.relative_to(_o)),depth_sha256=_hash.sha256(_depth_path.read_bytes()).hexdigest(),depth_valid_pixels=int(_valid.sum()),depth_repeat_p95_m=float(np.quantile(np.abs(_df[_both]-_d0[_both]),.95)) if _both.any() else None,image=str(_fn.relative_to(_o)),sha256=_hash.sha256(_a.tobytes()).hexdigest(),K=np.asarray(_cam.get_intrinsics_matrix()).tolist(),rendering_frame=_stamp,clipping_range=list(_uc.GetClippingRangeAttr().Get()),depth_available=True, freshness_proof=_proof[_n], source="direct_replicator_rgb_session_layer_bridge", wrapper_stamp_diagnostic_only=True)
        _results.append(_rec); (_o/'fresh_capture.json').write_text(_json.dumps(_results,indent=2,allow_nan=False)); print('FIXED',_req['task'],_req['phase'],flush=True)
finally:
    for _a in list(_ann.values())+list(_depth_ann.values()): _a.detach()
    with _Usd.EditContext(stage,stage.GetSessionLayer()): stage.RemovePrim(_marker)
    _sub=None
    # No USD save. This process is disposable; leave timeline paused.
assert len(_results)==9
