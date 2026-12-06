"""Static paired-state replay of final Tint; no MuJoCo dynamic stepping or output fitting."""
import os,json,hashlib,math,subprocess,traceback,xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
import mujoco as mj
from PIL import Image,ImageDraw
root=Path(os.environ['OUT']); mode=os.environ.get('PAIR_MODE','rgb'); assert mode in ('rgb','hdr')
model=root/'tint.xml'; binary=os.environ['RENDER']; srcdirs=('pose_red','pose_yellow','pose_blue')
read=lambda p:json.loads(Path(p).read_text()); sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
W,H=1280,720; lum=np.array([.2126,.7152,.0722]); m=mj.MjModel.from_xml_path(str(model)); d=mj.MjData(m)
J=mj.mjtObj.mjOBJ_JOINT; B=mj.mjtObj.mjOBJ_BODY; C=mj.mjtObj.mjOBJ_CAMERA; S=mj.mjtObj.mjOBJ_SITE; G=mj.mjtObj.mjOBJ_GEOM
names=[f'joint_{i}' for i in range(1,7)]+['gripper_joint_1','gripper_joint_2']; links=['base']+[f'link_{i}' for i in range(1,7)]+['tool1_1','tool1_2']; objects={'red':'Cube_7cm','yellow':'YellowCube','blue':'BlueCube'}
phases=['settle','pregrasp','approach','close','lift']
def ident(k,n):
    i=mj.mj_name2id(m,k,n); assert i>=0,n; return int(i)
def R(q):
    q=np.asarray(q,dtype=np.float64); z=np.empty(9,dtype=np.float64); mj.mju_quat2Mat(z,q/np.linalg.norm(q)); return z.reshape(3,3)
def pose(T):
    A=np.asarray(T,float); r=A[:3,:3]; r=r/np.linalg.norm(r,axis=0); assert np.allclose(r.T@r,np.eye(3),atol=1e-5) and np.linalg.det(r)>0
    return A[:3,3],r
def angle(A,B): return float(np.degrees(np.arccos(np.clip((np.trace(A.T@B)-1)/2,-1,1))))
def diff(p,r,T):
    q,s=pose(T); return dict(position_mm=float(np.linalg.norm(p-q)*1000),rotation_deg=angle(r,s))
def mat(p,r):
    T=np.eye(4); T[:3,:3]=r; T[:3,3]=p; return T
def rel(T0,T1):
    a,A=pose(T0); b,B=pose(T1); return mat(A.T@(b-a),A.T@B)
def pair_pose(p,r,T,srcbase,mjbase):
    D=diff(p,r,T); U=rel(mjbase,mat(p,r)); V=rel(srcbase,T); D['base_relative']=diff(U[:3,3],U[:3,:3],V); return D
qa=m.jnt_qposadr[[ident(J,n) for n in names]]; va=m.jnt_dofadr[[ident(J,n) for n in names]]; home=ident(mj.mjtObj.mjOBJ_KEY,'home')
def state_to_xml(s,dest):
    mj.mj_resetDataKeyframe(m,d,home); d.qpos[qa]=s['qpos']; d.qvel[va]=s['qvel']
    for n,(p,q) in s['objects'].items():
        a=int(m.jnt_qposadr[ident(J,n+'_free')]); q=np.array(q); d.qpos[a:a+7]=np.r_[p,q/np.linalg.norm(q)]
    mj.mj_forward(m,d)
    # Original final candidate is never modified; only keyframe state is changed in this temporary copy.
    tree=ET.parse(model); key=tree.find('.//key[@name="home"]'); key.set('qpos',' '.join(map(str,d.qpos))); key.set('qvel',' '.join(map(str,d.qvel))); tree.write(dest,encoding='utf-8')
    b=ident(B,'base'); mb=mat(d.xpos[b],d.xmat[b].reshape(3,3)); sb=s['matrices']['base']; result={}
    for n in links:
        i=ident(B,n); result[n]=pair_pose(d.xpos[i],d.xmat[i].reshape(3,3),s['matrices'][n],sb,mb)
    i=ident(S,'tool0'); result['tool0']=pair_pose(d.site_xpos[i],d.site_xmat[i].reshape(3,3),s['matrices']['tool0'],sb,mb)
    for n in ('left_Camera','right_Camera'):
        i=ident(C,n); result[n]=pair_pose(d.cam_xpos[i],d.cam_xmat[i].reshape(3,3),s['matrices'][n],sb,mb)
    table={}
    for n in ('Top','LegFrontLeft','LegFrontRight','LegBackLeft','LegBackRight'):
        i=ident(G,n); table[n]=diff(d.geom_xpos[i],d.geom_xmat[i].reshape(3,3),s['matrices'][n])
    objs={}
    for n,(p,q) in s['objects'].items():
        i=ident(B,n); objs[n]=diff(d.xpos[i],d.xmat[i].reshape(3,3),mat(p,R(q)))
    return result,table,objs

def render(xml,cam,dest,float_mode=False):
    env=dict(os.environ); env.pop('S2S_PERSIST_DIR',None); env.pop('S2S_FLOAT_TARGET',None); env.pop('S2S_SHUTTER_SECONDS',None)
    if float_mode: env['S2S_FLOAT_TARGET']='1'
    log=Path(str(dest)+'.log')
    with log.open('w') as f: subprocess.run([binary,str(xml),str(dest),'--backend=filament','--camera='+cam,'--width=1280','--height=720','--key=home','--steps=0','--geomgroup=111000'],env=env,stdout=f,stderr=subprocess.STDOUT,check=True,timeout=180)
    text=log.read_text(errors='replace'); assert 'S2S_CAMERA aperture=5 shutter=0.02 iso=100' in text, 'Effective source exposure not logged'
    assert 'missing required attributes' not in text, 'Renderer vertex warning'
    assert 'S2S_DITHER_EFFECTIVE=0 TAA=0' in text, 'Effective dither/TAA not logged'
    if not float_mode: assert dest.is_file()

def rgbmetrics(a,b,mask=None):
    a=np.asarray(a); b=np.asarray(b); assert a.shape==b.shape==(H,W,3) and a.dtype==b.dtype==np.uint8
    if mask is not None: a,b=a[mask],b[mask]
    if not a.size: return None
    af=a.astype(np.float32); bf=b.astype(np.float32); al=float((af@lum).mean()); bl=float((bf@lum).mean()); err=float(np.abs(af-bf).mean()/255)
    return dict(pixels=int(a.size//3),rgb_mae=err,isaac_luma=al,mj_luma=bl,relative_luma_error=(bl-al)/max(al,1e-6),isaac_mean_rgb=af.reshape(-1,3).mean(0).tolist(),mj_mean_rgb=bf.reshape(-1,3).mean(0).tolist())
def project(T,K,points):
    p,r=pose(T); v=(np.asarray(points)-p)@r; z=-v[:,2];
    if np.any(z<=.05): return None
    return np.c_[K[0,0]*v[:,0]/z+K[0,2],-K[1,1]*v[:,1]/z+K[1,2]]
def cube_corners(p,q):
    signs=np.array([[i,j,k] for i in [-1,1] for j in [-1,1] for k in [-1,1]],float)
    return signs*.0175@R(q).T+np.asarray(p)
def bboxmask(pts):
    if pts is None: return None,None
    b=[max(0,int(np.floor(pts[:,0].min()))),max(0,int(np.floor(pts[:,1].min()))),min(W,int(np.ceil(pts[:,0].max()))+1),min(H,int(np.ceil(pts[:,1].max()))+1)]
    if b[0]>=b[2] or b[1]>=b[3]: return None,None
    mask=np.zeros((H,W),bool); mask[b[1]:b[3],b[0]:b[2]]=True; return mask,b
def regions(s,K,a,b,cam):
    result={}; T=s['matrices'][cam]; combined=np.zeros((H,W),bool)
    for color,n in objects.items():
        p,q=s['objects'][n]; mask,bb=bboxmask(project(T,K,cube_corners(p,q)))
        if mask is None: result[color]=dict(projected_in_frame=False,visible_color_evidence=False); continue
        combined|=mask; pix=a[mask].astype(np.int16); r,g,bl=pix.T
        cm=(r-g>20)&(r-bl>20) if color=='red' else ((r-bl>20)&(g-bl>20)) if color=='yellow' else ((bl-r>20)&(bl-g>15))
        count=int(cm.sum()); rec=rgbmetrics(a,b,mask); rec.update(projected_in_frame=True,bbox=bb,matching_color_pixels=count,matching_color_fraction=float(cm.mean()),visible_color_evidence=bool(count>=20 and cm.mean()>=.05),note='Projected box ROI and source color evidence, not segmentation or an occlusion proof.'); result[color]=rec
    # Project source table top corners and restrict to projected polygon. It may still include occluding robot/objects.
    Tt=np.asarray(s['matrices']['Top']); p,r=pose(Tt); corners=np.array([[-.3,-.6,.025],[.3,-.6,.025],[.3,.6,.025],[-.3,.6,.025]])@r.T+p; uv=project(T,K,corners)
    if uv is not None:
        mask_img=Image.new('L',(W,H),0); ImageDraw.Draw(mask_img).polygon([tuple(v) for v in uv],fill=1); mask=np.asarray(mask_img).astype(bool)&~combined
        if mask.sum()>=100: result['table_projected_roi']=rgbmetrics(a,b,mask); result['table_projected_roi']['note']='Projected tabletop ROI, may contain occluders; not object segmentation.'
    return result

def get_samples(path):
    cfg=read(path/'pose_config.json'); s=read(path/'snapshots.json'); assert s['names']==names
    return cfg,s['snapshots']

def run_rgb():
    rows=[]; err=[]
    for directory in srcdirs:
        p=root/directory; task=directory.split('_')[-1]; out=root/'paired'/task; out.mkdir(parents=True,exist_ok=True)
        try: cfg,ss=get_samples(p)
        except Exception as e: err.append(dict(task=task,error=repr(e))); continue
        for s in ss:
            phase=s['phase']; rec=dict(task=task,phase=phase,capture_quality=s['capture_quality'],source_frame_metadata=s['frame_metadata'],hdr_meta=s.get('hdr'),hdr_error=s.get('hdr_error'),source_snapshot=s,views={}); rows.append(rec)
            try:
                assert phase in phases
                xml=out/(phase+'.xml'); poses,table,objs=state_to_xml(s,xml); rec.update(poses=poses,table=table,objects=objs,replay_xml=str(xml),replay_xml_sha256=sha(xml))
                for key,cam in [('primary','left_Camera'),('secondary','right_Camera')]:
                    ref=p/'isaac'/s['images'][cam]; a=np.asarray(Image.open(ref).convert('RGB')); assert hashlib.sha256(a.tobytes()).hexdigest()==s['frame_metadata'][cam]['rgb_sha256']; dst=out/(phase+'_'+cam+'.png'); render(xml,cam,dst); b=np.asarray(Image.open(dst).convert('RGB')); K=np.asarray(cfg['cameras'][key]['K'])
                    rec['views'][cam]=dict(metrics=rgbmetrics(a,b),regions=regions(s,K,a,b,cam),source_image=str(ref.relative_to(root)),mujoco_image=str(dst.relative_to(root)),source_sha256=sha(ref),mujoco_sha256=sha(dst))
            except Exception as e: rec.update(error=repr(e),traceback=traceback.format_exc())
            (root/'paired_rgb.json').write_text(json.dumps(dict(rows=rows,errors=err,model_sha256=sha(model),physics_steps=0),indent=2,allow_nan=False)); print(task,phase,list(rec['views']),rec.get('error',''),flush=True)
    (root/'paired_rgb.json').write_text(json.dumps(dict(rows=rows,errors=err,model_sha256=sha(model),physics_steps=0),indent=2,allow_nan=False))
    # Reference preservation across independent RGB-only and separate-HDR source runs at matched states only.
    ref=[]
    try:
        ca,aa=get_samples(root/'pose_red_rgb'); cb,bb=get_samples(root/'pose_red');
        for sa in aa:
            sb=next((s for s in bb if s['phase']==sa['phase']),None)
            if sb is None: continue
            rec=dict(phase=sa['phase'],settings_equal=ca['rtx']==cb['rtx'],views={},matched=False)
            arm=float(np.max(np.abs(np.asarray(sa['qpos'])[:6]-np.asarray(sb['qpos'])[:6]))); finger=float(np.max(np.abs(np.asarray(sa['qpos'])[6:]-np.asarray(sb['qpos'])[6:])))
            obj=max(float(np.linalg.norm(np.asarray(sa['objects'][n][0])-np.asarray(sb['objects'][n][0]))) for n in sa['objects']); obrot=max(angle(R(sa['objects'][n][1]),R(sb['objects'][n][1])) for n in sa['objects'])
            rec.update(arm_max_rad=arm,finger_max_m=finger,object_max_m=obj,object_max_rotation_deg=obrot)
            matched=arm<=.005 and finger<=.0005 and obj<=.002 and obrot<=.5 and rec['settings_equal'] and sa['capture_quality']['stable_window_pass'] and sb['capture_quality']['stable_window_pass']
            for cam in ('left_Camera','right_Camera'):
                p,r=pose(sa['matrices'][cam]); delta=diff(p,r,sb['matrices'][cam]); matched=matched and delta['position_mm']<=2 and delta['rotation_deg']<=.1
                a=np.asarray(Image.open(root/'pose_red_rgb'/'isaac'/sa['images'][cam]).convert('RGB')); b=np.asarray(Image.open(root/'pose_red'/'isaac'/sb['images'][cam]).convert('RGB'))
                rec['views'][cam]=dict(camera_delta=delta,metrics=rgbmetrics(a,b))
            rec['matched']=bool(matched); rec['rgb_preserved']=bool(matched and all(abs(v['metrics']['relative_luma_error'])<=.02 and v['metrics']['rgb_mae']<=2/255 for v in rec['views'].values())); ref.append(rec)
    except Exception as e: ref.append(dict(error=repr(e),matched=False,rgb_preserved=False))
    (root/'source_rgb_control.json').write_text(json.dumps(ref,indent=2,allow_nan=False))
    for task in objects:
        rr=[r for r in rows if r['task']==task and 'left_Camera' in r['views']]
        if not rr: continue
        im=Image.new('RGB',(1280,390*len(rr)),(20,20,20)); draw=ImageDraw.Draw(im)
        for i,r in enumerate(rr):
            v=r['views']['left_Camera']; y=i*390; draw.text((8,y+5),f"{task} / {r['phase']} | Isaac original RGB (left) / MuJoCo Tint (right)",fill='white')
            for j,k in enumerate(('source_image','mujoco_image')): im.paste(Image.open(root/v[k]).convert('RGB').resize((640,360),Image.Resampling.LANCZOS),(j*640,y+30))
        im.save(root/f'comparison_{task}.png')
    if not rows or any('error' in r for r in rows) or err: raise SystemExit(2)

def run_hdr():
    rows=[]; rr=read(root/'paired_rgb.json')['rows']
    for r in rr:
        if 'left_Camera' not in r['views'] or not r.get('hdr_meta'): continue
        task=r['task']; phase=r['phase']; rec=dict(task=task,phase=phase); rows.append(rec)
        try:
            xml=Path(r['replay_xml']); assert sha(xml)==r['replay_xml_sha256']; dest=root/'paired'/task/(phase+'_left_hdr.raw'); render(xml,'left_Camera',dest,True)
            h=np.fromfile(dest,np.float32); assert h.size==H*W*4; h=h.reshape(H,W,4); assert np.isfinite(h[:,:,:3]).all() and h[:,:,:3].max()>0; hp=dest.with_suffix('.npz'); np.savez_compressed(hp,data=h); dest.unlink()
            sp=root/('pose_'+task)/'isaac'/r['hdr_meta']['path']; s=np.load(sp)['data']; assert s.shape==(H,W,4) and np.issubdtype(s.dtype,np.floating) and np.isfinite(s[:,:,:3]).all()
            a=s[:,:,:3].astype(np.float32); b=h[:,:,:3]; rec.update(isaac_hdr_max=float(a.max()),mj_hdr_max=float(b.max()),isaac_hdr_mean=float(a.mean()),mj_hdr_mean=float(b.mean()),hdr_mae=float(np.abs(a-b).mean()),normalized_hdr_mae=float(np.abs(a-b).mean()/max(float(np.abs(a).mean()),1e-9)),source_hdr=str(sp.relative_to(root)),mj_hdr=str(hp.relative_to(root)),source_hdr_sha256=sha(sp),mj_hdr_sha256=sha(hp),source_hdr_exact_timestamp_match=False,physical_unit_equivalence=False)
        except Exception as e: rec.update(error=repr(e),traceback=traceback.format_exc())
        (root/'paired_hdr.json').write_text(json.dumps(rows,indent=2,allow_nan=False)); print('HDR',task,phase,rec.get('hdr_mae'),rec.get('error',''),flush=True)
    if not rows: (root/'paired_hdr.json').write_text('[]')
    if not rows or any('error' in r for r in rows): raise SystemExit(2)
if __name__=='__main__':
    if mode=='rgb': run_rgb()
    else: run_hdr()
