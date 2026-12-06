"""Re-derive checks from final XML and fresh Isaac source/runtime data; no mj_step."""
import json, os, math, hashlib, traceback, xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
import mujoco as mj
from common import srgb_encode
root=Path(os.environ['OUT']); ar=root/'isaac_audit'; model=root/'tint.xml'
read=lambda p:json.loads(Path(p).read_text())
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
checks={}
def save(): (root/'static_checks.json').write_text(json.dumps(checks,indent=2,allow_nan=False))
def check(name,func):
    try: checks[name]=func()
    except Exception as e: checks[name]=dict(status='BLOCKED',error=repr(e),traceback=traceback.format_exc())
    save(); print(name,checks[name]['status'],flush=True)
m=mj.MjModel.from_xml_path(str(model)); assert mj.__version__=='3.15.0'
d=mj.MjData(m); mj.mj_resetData(m,d); mj.mj_forward(m,d)
x=ET.parse(model).getroot()
B=mj.mjtObj.mjOBJ_BODY; J=mj.mjtObj.mjOBJ_JOINT; G=mj.mjtObj.mjOBJ_GEOM; C=mj.mjtObj.mjOBJ_CAMERA; S=mj.mjtObj.mjOBJ_SITE
names=[f'joint_{i}' for i in range(1,7)]+['gripper_joint_1','gripper_joint_2']
body_names=[f'link_{i}' for i in range(1,7)]+['tool1_1','tool1_2']
base='/World/a0509/'
obj_paths={'BlueCube':'/World/Environment/Objects/BlueCube','YellowCube':'/World/Environment/Objects/YellowCube','Cube_7cm':'/World/Cube_7cm'}
def ident(kind,name):
    i=mj.mj_name2id(m,kind,name); assert i>=0,(kind,name); return int(i)
def R(q):
    a=np.asarray(q,dtype=np.float64); assert a.shape==(4,) and np.isfinite(a).all() and np.linalg.norm(a)>0
    z=np.empty(9,dtype=np.float64); mj.mju_quat2Mat(z,a/np.linalg.norm(a)); return z.reshape(3,3)
def rotdeg(A,B):
    return float(np.degrees(np.arccos(np.clip((np.trace(np.asarray(A).T@np.asarray(B))-1)/2,-1,1))))
def maxerr(a,b): return float(np.max(np.abs(np.asarray(a,dtype=float)-np.asarray(b,dtype=float))))
def norm(a): return float(np.linalg.norm(a))
def pose(T):
    A=np.asarray(T,dtype=float); s=np.linalg.norm(A[:3,:3],axis=0); Q=A[:3,:3]/s; assert np.linalg.det(Q)>0 and np.allclose(Q.T@Q,np.eye(3),atol=1e-5)
    return A[:3,3],Q,s
# Unconditional runtime dump, independent of source extraction success.
compiled={'model_sha256':sha(model),'version':mj.__version__,'timestep':float(m.opt.timestep),'gravity':m.opt.gravity.tolist(),'extent':float(m.stat.extent),'near_far_m':[float(m.vis.map.znear*m.stat.extent),float(m.vis.map.zfar*m.stat.extent)],'bodies':{},'joints':{},'geoms':[],'cameras':{}}
for i in range(m.nbody):
    n=mj.mj_id2name(m,B,i) or f'id_{i}'; compiled['bodies'][n]={'parent':mj.mj_id2name(m,B,int(m.body_parentid[i])),'mass':float(m.body_mass[i]),'com':m.body_ipos[i].tolist(),'inertia_diag':m.body_inertia[i].tolist(),'principal_quat':m.body_iquat[i].tolist(),'inertia_tensor':(np.zeros((3,3)) if np.all(m.body_inertia[i]==0) else R(m.body_iquat[i])@np.diag(m.body_inertia[i])@R(m.body_iquat[i]).T).tolist(),'local_pos':m.body_pos[i].tolist(),'local_quat':m.body_quat[i].tolist()}
for i in range(m.njnt):
    n=mj.mj_id2name(m,J,i) or f'id_{i}'; compiled['joints'][n]={'type':int(m.jnt_type[i]),'body':mj.mj_id2name(m,B,int(m.jnt_bodyid[i])),'axis':m.jnt_axis[i].tolist(),'anchor':m.jnt_pos[i].tolist(),'range':m.jnt_range[i].tolist(),'limited':bool(m.jnt_limited[i])}
for i in range(m.ngeom):
    compiled['geoms'].append(dict(id=i,name=mj.mj_id2name(m,G,i),body=mj.mj_id2name(m,B,int(m.geom_bodyid[i])),type=int(m.geom_type[i]),size=m.geom_size[i].tolist(),local_pos=m.geom_pos[i].tolist(),local_quat=m.geom_quat[i].tolist(),world_pos=d.geom_xpos[i].tolist(),friction=m.geom_friction[i].tolist(),condim=int(m.geom_condim[i]),margin=float(m.geom_margin[i]),gap=float(m.geom_gap[i]),solref=m.geom_solref[i].tolist(),solimp=m.geom_solimp[i].tolist(),contype=int(m.geom_contype[i]),conaffinity=int(m.geom_conaffinity[i])))
for i in range(m.ncam):
    n=mj.mj_id2name(m,C,i); compiled['cameras'][n]=dict(body=mj.mj_id2name(m,B,int(m.cam_bodyid[i])),pos=m.cam_pos[i].tolist(),quat=m.cam_quat[i].tolist(),fovy=float(m.cam_fovy[i]),intrinsic=m.cam_intrinsic[i].tolist(),sensor_size=m.cam_sensorsize[i].tolist(),resolution=m.cam_resolution[i].tolist())
(root/'mujoco_runtime.json').write_text(json.dumps(compiled,indent=2,allow_nan=False))
def joints():
    src=read(ar/'isaac_source.json'); p=src['prims']; rows={}
    assert abs(float(src['meters_per_unit'])-1)<1e-10 and src['up_axis']=='Z'
    for n in names:
        q=p[base+'joints/'+n]; a=q['attrs']; rel=q['relationships']; j=ident(J,n); b=int(m.jnt_bodyid[j]); child=rel['physics:body1'][0].split('/')[-1]; parent=rel['physics:body0'][0].split('/')[-1]; hinge=q['type']=='PhysicsRevoluteJoint'; axis={'X':[1,0,0],'Y':[0,1,0],'Z':[0,0,1]}[a['physics:axis']]
        limits=np.array([a['physics:lowerLimit'],a['physics:upperLimit']],float); limits=np.deg2rad(limits) if hinge else limits
        vals=dict(parent_equal=mj.mj_id2name(m,B,int(m.body_parentid[b]))==parent,child_equal=mj.mj_id2name(m,B,b)==child,type_equal=int(m.jnt_type[j])==int(mj.mjtJoint.mjJNT_HINGE if hinge else mj.mjtJoint.mjJNT_SLIDE),axis_error=norm(m.jnt_axis[j]-np.array(axis)),parent_anchor_error_m=norm(m.body_pos[b]-np.asarray(a['physics:localPos0'])),parent_rotation_error_deg=rotdeg(R(m.body_quat[b]),R(a['physics:localRot0'])),child_anchor_error_m=norm(m.jnt_pos[j]-np.asarray(a['physics:localPos1'])),child_frame_rotation_deg=rotdeg(np.eye(3),R(a['physics:localRot1'])),limit_max_error=maxerr(m.jnt_range[j],limits),limited=bool(m.jnt_limited[j]),limit_units='rad' if hinge else 'm')
        vals['pass']=bool(vals['parent_equal'] and vals['child_equal'] and vals['type_equal'] and vals['limited'] and vals['axis_error']<=1e-6 and vals['parent_anchor_error_m']<=1e-4 and vals['parent_rotation_error_deg']<=.01 and vals['child_anchor_error_m']<=1e-4 and vals['child_frame_rotation_deg']<=.01 and vals['limit_max_error']<=1e-6); rows[n]=vals
    b=ident(B,'base'); nominal=read(ar/'isaac_nominal.json'); bp,br,_=pose(nominal[base+'base']['matrix']); basecheck=dict(fixed_root=bool(m.body_parentid[b]==0 and m.body_jntnum[b]==0),position_error_m=norm(m.body_pos[b]-bp),rotation_error_deg=rotdeg(R(m.body_quat[b]),br))
    ok=all(r['pass'] for r in rows.values()) and basecheck['fixed_root'] and basecheck['position_error_m']<=1e-4 and basecheck['rotation_error_deg']<=.01
    return dict(status='CONFIG_PASS' if ok else 'FAIL',joints=rows,base=basecheck,source_joint_count=len(rows),scope='Authored parent/child, joint anchors, axes, limits and fixed-base nominal pose; not proof of dynamic constraint equivalence')
def mass():
    src=read(ar/'isaac_source.json'); p=src['prims']; runtime=read(ar/'isaac_runtime.json'); rows={}
    for n,sp in {**{n:base+n for n in body_names},**obj_paths}.items():
        i=ident(B,n); rv=runtime[sp]; assert rv['count']==1,(n,rv)
        ms=float(np.asarray(rv['get_masses']).reshape(-1)[0]); com=np.asarray(rv['get_coms'],float).reshape(-1,7)[0]; inertia=np.asarray(rv['get_inertias'],float).reshape(3,3)
        M=R(m.body_iquat[i])@np.diag(m.body_inertia[i])@R(m.body_iquat[i]).T
        vals=dict(source_mass=ms,mujoco_mass=float(m.body_mass[i]),mass_rel_error=abs(float(m.body_mass[i])-ms)/ms,source_com=com[:3].tolist(),mujoco_com=m.body_ipos[i].tolist(),com_error_m=norm(m.body_ipos[i]-com[:3]),source_runtime_inertia=inertia.tolist(),mujoco_inertia=M.tolist(),runtime_inertia_relative_frobenius=norm(M-inertia)/norm(inertia))
        if n in body_names:
            a=p[sp]['attrs']; Q=R(a['physics:principalAxes']); authored=Q@np.diag(a['physics:diagonalInertia'])@Q.T
            vals.update(authored_inertia_relative_frobenius=norm(M-authored)/norm(authored),source_runtime_vs_authored_inertia_relative_frobenius=norm(inertia-authored)/norm(authored),authored_com_error_m=norm(m.body_ipos[i]-a['physics:centerOfMass']),authored_mass_relative_error=abs(float(m.body_mass[i])-float(a['physics:mass']))/float(a['physics:mass']))
        vals['pass']=bool(vals['mass_rel_error']<=1e-5 and vals['com_error_m']<=1e-5 and vals['runtime_inertia_relative_frobenius']<=1e-5 and all(vals.get(k,0)<=1e-5 for k in ['authored_inertia_relative_frobenius','source_runtime_vs_authored_inertia_relative_frobenius','authored_com_error_m','authored_mass_relative_error'])); rows[n]=vals
    scenes=[q['attrs'] for q in p.values() if q['type']=='PhysicsScene']; assert len(scenes)==1; sc=scenes[0]; grav=np.array(sc['physics:gravityDirection'])*float(sc['physics:gravityMagnitude']); hz=float(sc['physxScene:timeStepsPerSecond']); e=norm(m.opt.gravity-grav)
    ok=all(r['pass'] for r in rows.values()) and e<=1e-5 and abs(m.opt.timestep-1/hz)<=1e-10
    b=ident(B,'base'); return dict(status='CONFIG_PASS' if ok else 'FAIL',movable_bodies=rows,gravity_error=e,source_hz=hz,mj_hz=1/m.opt.timestep,fixed_base_difference=dict(source_mass=runtime[base+'base'].get('get_masses'),mujoco_mass=float(m.body_mass[b]),note='Fixed PhysX constraint versus static MuJoCo body. Not a moving-body inertia match.'),source_material_properties={k:v.get('get_material_properties') for k,v in runtime.items()},friction_note='MuJoCo geom friction parameters are dumped separately; cross-engine effective pair friction is not established by this check. Earlier table/floor tests not re-labelled as new measurements.')
def read_obj(path,kind):
    with open(path) as f:
        if kind=='f': return np.asarray([[int(k.split('/')[0])-1 for k in l[2:].split()] for l in f if l.startswith('f ')],dtype=np.int64)
        return np.loadtxt((l[len(kind)+1:] for l in f if l.startswith(kind+' ')),dtype=float)
def facecanon(f):
    a=np.sort(np.asarray(f,dtype=np.int64),axis=1); return a[np.lexsort((a[:,2],a[:,1],a[:,0]))]
def collision():
    from scipy.spatial import cKDTree,ConvexHull
    src=read(ar/'source_collision.json'); manifest=read(Path(__file__).with_name('mesh_manifest.json')); rows={}
    for item in manifest:
        if item['mode']!='collisions': continue
        n=item['name']; rr=src.get(n,{}); res={'source':rr}; rows[n]=res
        try:
            g=ident(G,n); mid=int(m.geom_dataid[g]); owner=item['owner'].split('/')[-1]; bid=int(m.geom_bodyid[g]); assert mj.mj_id2name(m,B,bid)==owner and int(m.geom_type[g])==int(mj.mjtGeom.mjGEOM_MESH) and (m.geom_contype[g] or m.geom_conaffinity[g])
            meshname=mj.mj_id2name(m,mj.mjtObj.mjOBJ_MESH,mid); file=x.find(f"./asset/mesh[@name='{meshname}']").get('file'); assert Path(file).resolve()==Path(item['file']).resolve() and sha(file)==rr['obj_sha256']
            v=read_obj(file,'v').reshape(-1,3); f=read_obj(file,'f').reshape(-1,3); i=int(m.mesh_vertadr[mid]); N=int(m.mesh_vertnum[mid]); cv=np.asarray(m.mesh_vert[i:i+N],float)@R(m.geom_quat[g]).T+m.geom_pos[g]
            j=int(m.mesh_faceadr[mid]); F=int(m.mesh_facenum[mid]); cf=np.asarray(m.mesh_face[j:j+F],dtype=np.int64)
            assert np.min(cf)>=0 and np.max(cf)<N
            # Same-coordinate duplicates are canonicalized for triangulation comparison.
            uv, inv=np.unique(v,axis=0,return_inverse=True); tree=cKDTree(uv); dist,ix=tree.query(cv,k=1); back,_=cKDTree(cv).query(uv,k=1)
            ferr=bool(F==len(f) and np.array_equal(facecanon(inv[f]),facecanon(ix[cf])))
            # A mathematical convex hull is NOT the PhysX cooked hull or contact surface.
            hv=ConvexHull(uv); hm=ConvexHull(cv); hvol=abs(float(hv.volume-hm.volume))/max(float(hv.volume),1e-15); harea=abs(float(hv.area-hm.area))/max(float(hv.area),1e-15)
            res.update(obj_vertex_count=len(v),compiled_vertex_count=N,obj_face_count=len(f),compiled_face_count=F,nearest_forward_max_m=float(dist.max()),nearest_reverse_max_m=float(back.max()),triangles_match_ignoring_winding_and_duplicate_coordinates=ferr,mathematical_hull_volume_source=float(hv.volume),mathematical_hull_volume_mj=float(hm.volume),hull_volume_rel_error=hvol,hull_surface_area_rel_error=harea)
            res['raw_geometry_pass']=bool(rr.get('pass') and max(dist.max(),back.max())<=1e-6 and ferr and hvol<=1e-4 and harea<=1e-4)
        except Exception as e: res.update(error=repr(e),raw_geometry_pass=False)
        (root/'collision_mesh_checks.json').write_text(json.dumps(rows,indent=2,allow_nan=False)); print('collision',n,res.get('raw_geometry_pass'),flush=True)
    ok=len(rows)==18 and all(r['raw_geometry_pass'] for r in rows.values())
    return dict(status='PARTIAL' if ok else 'FAIL',raw_geometry_pass=ok,verified_count=sum(r['raw_geometry_pass'] for r in rows.values()),expected_count=18,detail_file='collision_mesh_checks.json',cooked_physx_hull_verified=False,actual_contact_surface_verified=False,note='Raw authored points/triangles, compiled mesh, and mathematical hull only. PhysX cooked collision shape/contact behavior must be independently measured.')
def environment():
    src=read(ar/'isaac_source.json'); nom=read(ar/'isaac_nominal.json'); uvsrc=read(ar/'isaac_uv.json'); p=src['prims']; rows={}
    for n in ['Top','LegFrontLeft','LegFrontRight','LegBackLeft','LegBackRight',*obj_paths]:
        sp=obj_paths.get(n,'/World/Environment/Table/'+n); nrow=nom[sp]; sp0,sr,ss=pose(nrow['matrix']); half=ss*float(nrow['attrs']['size'])/2
        if n in obj_paths:
            b=ident(B,n); assert m.body_geomnum[b]==1; g=int(m.body_geomadr[b]); center=d.geom_xpos[g]; rr=d.geom_xmat[g].reshape(3,3)
        else: g=ident(G,n); center=d.geom_xpos[g]; rr=d.geom_xmat[g].reshape(3,3)
        vals=dict(position_error_m=norm(center-sp0),rotation_error_deg=rotdeg(rr,sr),halfsize_error_m=maxerr(m.geom_size[g],half),source_center_m=sp0.tolist(),mj_center_m=center.tolist(),source_halfsize_m=half.tolist(),mj_halfsize_m=m.geom_size[g].tolist(),box_type=bool(m.geom_type[g]==mj.mjtGeom.mjGEOM_BOX),collidable=bool(m.geom_contype[g] and m.geom_conaffinity[g]))
        vals['pass']=bool(vals['position_error_m']<=1e-4 and vals['rotation_error_deg']<=.01 and vals['halfsize_error_m']<=1e-6 and vals['box_type'] and vals['collidable']); rows[n]=vals
    textures={}
    for n,sp,look,tex in [('Top','/World/Environment/Table/TopWoodSurface','TableLightOak','oak'),('floor','/World/GroundPlane/CollisionMesh','ArtificialTurf','turf')]:
        k='source_uv_'+n; sg=uvsrc[sp]; T=np.asarray(sg['matrix']); vv=np.asarray(sg['points'])@T[:3,:3].T+T[:3,3]; uu=np.asarray(sg['uv'],float); assert vv.shape==(4,3) and uu.shape==(4,2) and sg['face_indices']==[0,1,2,3]
        lookp='/World/Environment/Looks/'+look; al=p[lookp+'/Albedo']['attrs']; rpt=np.asarray(p[lookp+'/UVTransform']['attrs']['inputs:scale'],float) if n=='floor' else np.ones(2)
        tr=x.find(f"./asset/texture[@name='{tex}']"); f=tr.get('file'); mm=x.find(f"./asset/material[@name='{k}']"); src_rgba=al['inputs:scale']; expected=[srgb_encode(float(v)) for v in src_rgba[:3]]+[src_rgba[3]]; rgba=list(map(float,mm.get('rgba').split()))
        obj=x.find(f"./asset/mesh[@name='{k}']").get('file'); ve=read_obj(obj,'v').reshape(-1,3); ue=read_obj(obj,'vt').reshape(-1,2); assert len(ve)==len(ue)==8
        # OBJ has four top vertices and four auxiliary underside vertices; use authored XML geom transform.
        gg=x.find(f".//geom[@name='{k}']"); g=ident(G,k); pos=np.array(list(map(float,gg.get('pos').split()))); world=ve[:4]+pos; mid=int(m.geom_dataid[g])
        rr=dict(texture_sha_match=sha(f)==al['inputs:file']['sha256'],source_texture_sha256=al['inputs:file']['sha256'],mujoco_texture_sha256=sha(f),source_color_space=al.get('inputs:sourceColorSpace'),uv_repeat=rpt.tolist(),uv_max_error=maxerr(ue[:4],uu*rpt),visual_top_vertex_max_error_m=maxerr(world,vv),tint_encoded_max_error=maxerr(rgba,expected),compiled_uv_count=int(m.mesh_texcoordnum[mid]),noncolliding=bool(m.geom_contype[g]==0 and m.geom_conaffinity[g]==0))
        rr['pass']=bool(rr['texture_sha_match'] and rr['uv_max_error']<=1e-6 and rr['visual_top_vertex_max_error_m']<=1e-6 and rr['tint_encoded_max_error']<=1e-6 and rr['compiled_uv_count']>=4 and rr['noncolliding']); textures[n]=rr
    f=ident(G,'floor'); ground=dict(plane=bool(m.geom_type[f]==mj.mjtGeom.mjGEOM_PLANE),z_m=float(d.geom_xpos[f,2]),friction=m.geom_friction[f].tolist(),note='Infinite collision plane; finite 50m visual mesh. Only task area geometry is intended to match.')
    ok=all(v['pass'] for v in rows.values()) and all(v['pass'] for v in textures.values()) and ground['plane'] and abs(ground['z_m'])<=1e-6
    return dict(status='CONFIG_PASS' if ok else 'FAIL',table_cube=rows,textures=textures,ground=ground,limitations=['Texture byte hashes, UV coordinates, nominal tints and collision extents; not proof of sampler/color-space/BRDF response in every pose.'])
def camera():
    s=read(ar/'isaac_camera.json'); nom=read(ar/'isaac_nominal.json'); source=read(ar/'isaac_source.json'); rows={}
    for n in ('left_Camera','right_Camera'):
        p=base+'link_6/tool0/'+n; cs=s['cameras'][p]; i=ident(C,n); T=np.linalg.inv(np.asarray(nom[base+'link_6']['matrix']))@np.asarray(nom[p]['matrix']); pos,rot,_=pose(T)
        f=360/math.tan(math.radians(float(m.cam_fovy[i]))/2); K=np.array([[f,0,640],[0,f,360],[0,0,1.]])
        ks=np.asarray(cs['get_intrinsics_matrix'],float); clip=[float(m.vis.map.znear*m.stat.extent),float(m.vis.map.zfar*m.stat.extent)]; attrs=source['prims'][p]['attrs']
        lens={k:v for k,v in attrs.items() if any(w in k.lower() for w in ('distort','fisheye','projection','apertureoffset'))}; distort=cs.get('get_lens_distortion_model'); projection=attrs.get('projection');
        vals=dict(source_K=ks.tolist(),mj_pinhole_K=K.tolist(),K_max_error_px=maxerr(ks,K),source_resolution=cs.get('get_resolution'),source_frequency=cs.get('get_frequency'),camera_local_pos_error_m=norm(m.cam_pos[i]-pos),camera_local_rotation_error_deg=rotdeg(R(m.cam_quat[i]),rot),source_clipping_m=cs.get('get_clipping_range'),mj_scene_clipping_m=clip,clipping_config_error=maxerr(clip,cs['get_clipping_range']),source_projection=projection,source_lens_distortion_model=distort,lens_attrs=lens,actual_renderer_clipping_unverified=True)
        vals['config_pass']=bool(vals['K_max_error_px']<=.01 and vals['source_resolution']==[1280,720] and abs(float(vals['source_frequency'])-10)<=1e-6 and vals['camera_local_pos_error_m']<=1e-4 and vals['camera_local_rotation_error_deg']<=.01 and vals['clipping_config_error']<=1e-3 and projection=='perspective'); rows[n]=vals
    return dict(status='CONFIG_PASS' if all(r['config_pass'] for r in rows.values()) else 'FAIL',cameras=rows,rtx=s['settings'],note='Camera intrinsics/attachment and scene clip configuration; actual lens distortion and projection clipping require renderer-level test.')
for n,f in [('G02',joints),('G03',collision),('G04',mass),('G05',environment),('G07_CONFIG',camera)]: check(n,f)
