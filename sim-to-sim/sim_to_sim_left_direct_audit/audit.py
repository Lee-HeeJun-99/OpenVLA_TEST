import sys,os,json,re,hashlib,subprocess,copy,ast,math
import xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
from PIL import Image

ref,out=map(Path,sys.argv[1:3]); poses=('red_pregrasp','yellow_pregrasp','blue_pregrasp')
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
def dump(name,data): (out/name).write_text(json.dumps(data,indent=2,allow_nan=False))
def load(p): return json.loads(p.read_text())
def rgb(p):
    a=np.asarray(Image.open(p).convert('RGB')); assert a.shape==(720,1280,3); return a

def local_direction(deg):
    x,y,z=np.deg2rad(deg); cx,sx=np.cos(x),np.sin(x);cy,sy=np.cos(y),np.sin(y);cz,sz=np.cos(z),np.sin(z)
    rx=np.array([[1,0,0],[0,cx,-sx],[0,sx,cx]]);ry=np.array([[cy,0,sy],[0,1,0],[-sy,0,cy]]);rz=np.array([[cz,-sz,0],[sz,cz,0],[0,0,1]])
    return rz@ry@rx@np.array([0.,0.,-1.])
def norm(v):
    v=np.asarray(v,dtype=float); assert np.linalg.norm(v)>0;return v/np.linalg.norm(v)
def angle(a,b): return float(np.degrees(np.arctan2(np.linalg.norm(np.cross(norm(a),norm(b))),np.dot(norm(a),norm(b)))))
def light_parts(tree):
    w=tree.find('worldbody'); assert w is not None
    ls=list(tree.findall('.//light')); assert len(ls)==2 and all(l in list(w) for l in ls),'Unexpected light hierarchy'
    d=[l for l in ls if l.get('directional')=='true']; e=[l for l in ls if l.get('type')=='image']; assert len(d)==len(e)==1
    assert float(d[0].get('intensity'))>0 and float(e[0].get('intensity'))>0
    return w,d[0],e[0]
def prior_world(lightpath):
    path=Path(os.environ.get('OLD_USD','/nonexistent'))
    if not path.is_file(): return {'status':'older composed stage file unavailable'}
    j=load(path); matches=[p for p in j.get('prims',[]) if p.get('path')==lightpath and p.get('type')=='DistantLight']
    if len(matches)!=1: return {'status':'older stage light not uniquely found','source_sha256':sha(path)}
    p=matches[0]; matrix=p.get('world_matrix_row_vector')
    if matrix is None: return {'status':'older world matrix unavailable','source_sha256':sha(path)}
    a=np.asarray(matrix,dtype=float); assert a.shape==(4,4)
    return {'status':'historical composed-stage evidence only, not live pose readback','source_sha256':sha(path),'matrix_row_vector':a.tolist(),'direction':norm(np.array([0.,0.,-1.])@a[:3,:3]).tolist(),'attributes':p.get('attributes',{})}

def static_trace():
    rows=[]
    for pose in poses:
        tree=ET.parse(ref/'paired/reference/fresh'/pose/'state.xml'); w,d,e=light_parts(tree)
        inv=load(ref/'conv/fresh'/pose/'light_inventory.json'); direct=[a for a in inv if a['type']=='DistantLight']; dome=[a for a in inv if a['type']=='DomeLight'];assert len(direct)==len(dome)==1
        a=direct[0]['attributes']; r=ast.literal_eval(a['xformOp:rotateXYZ']); assert a['xformOpOrder']=='[xformOp:rotateXYZ]'
        local=local_direction(r); direction=norm([float(x) for x in d.get('dir').split()]); older=prior_world(direct[0]['path'])
        rows.append(dict(pose=pose,isaac_direct=direct[0],isaac_dome=dome[0],mj_direct=d.attrib,mj_dome=e.attrib,local_euler_xyz_direction=local.tolist(),xml_direction=direction.tolist(),local_direction_difference_deg=angle(local,direction),historical_world=older,historical_world_difference_deg=angle(older['direction'],direction) if 'direction' in older else None,world_direction_current_verified=False))
    dump('static_light_trace.json',rows);return rows

def source_trace():
    source=Path(os.environ['SOURCE']); build=Path(os.environ['BUILD']); dst=out/'source_evidence';dst.mkdir(exist_ok=True)
    roots={'mujoco':source/'src/render/filament','filament':build/'_deps/filament-src'}
    pattern=re.compile(r'intensityCandela|setIntensityCandela|light_diffuse|ModelLights::Update|model_lights_.*Update|mjrf_setLightColor|light_xdir|shadowBulbRadius|sunAngularRadius|directional.*lux|lux.*directional|illuminance|shadowCascades',re.I)
    index=[]
    for label,root in roots.items():
        if not root.is_dir(): index.append({'root':str(root),'status':'missing'});continue
        for p in sorted(root.rglob('*')):
            if not p.is_file() or p.suffix.lower() not in {'.cc','.cpp','.h','.fs','.glsl','.mat','.inl'}: continue
            if label=='filament' and not re.search(r'light|shadow',p.name,re.I): continue
            if p.stat().st_size>2_000_000: continue
            try: s=p.read_text(errors='replace').splitlines()
            except OSError:continue
            matches=[i for i,l in enumerate(s) if pattern.search(l)]
            if not matches:continue
            dest=dst/label/p.relative_to(root);dest.parent.mkdir(parents=True,exist_ok=True)
            import shutil;shutil.copy2(p,dest)
            index.append(dict(file=str(dest.relative_to(out)),sha256=sha(p),matches=[{'line':i+1,'text':s[i]} for i in matches]))
    dump('source_index.json',index)

def runtime_model(xml):
    import mujoco as mj
    m=mj.MjModel.from_xml_path(str(xml)); d=mj.MjData(m)
    home=mj.mj_name2id(m,mj.mjtObj.mjOBJ_KEY,'home'); assert home>=0
    mj.mj_resetDataKeyframe(m,d,home);mj.mj_forward(m,d); assert m.nlight==2
    def arr(k): return np.asarray(getattr(m,k)).tolist() if hasattr(m,k) else None
    fields={k:arr(k) for k in ('light_type','light_bodyid','light_texid','light_active','light_intensity','light_diffuse','light_specular','light_ambient','light_pos','light_dir','light_pos0','light_dir0','light_castshadow','light_bulbradius','light_range','light_cutoff')}
    fields.update(names=[mj.mj_id2name(m,mj.mjtObj.mjOBJ_LIGHT,i) for i in range(m.nlight)],light_xdir=np.asarray(d.light_xdir).tolist(),light_xpos=np.asarray(d.light_xpos).tolist(),time=float(d.time),shadowclip=float(m.vis.map.shadowclip),shadowsize=int(m.vis.quality.shadowsize),headlight_active=int(m.vis.headlight.active))
    assert fields['headlight_active']==0
    assert fields['light_texid'] is not None
    direct=[i for i,x in enumerate(fields['light_texid']) if x<0];dome=[i for i,x in enumerate(fields['light_texid']) if x>=0];assert len(direct)==len(dome)==1
    fields.update(direct_index=direct[0],dome_index=dome[0]);return fields

def render(xml,dest):
    env=dict(os.environ);env.pop('S2S_FLOAT_TARGET',None);env.pop('S2S_PERSIST_DIR',None);env.pop('S2S_SHUTTER_SECONDS',None)
    log=Path(str(dest)+'.log')
    with log.open('w') as f:subprocess.run([os.environ['RENDER'],str(xml),str(dest),'--backend=filament','--camera=left_Camera','--width=1280','--height=720','--key=home','--steps=0','--geomgroup=111000'],env=env,stdout=f,stderr=subprocess.STDOUT,check=True,timeout=180)
    s=log.read_text(errors='replace');assert 'S2S_CAMERA aperture=5 shutter=0.02 iso=100' in s and 'S2S_DITHER_EFFECTIVE=0 TAA=0' in s and 'missing required attributes' not in s
    assert dest.open('rb').read(8)==b'\x89PNG\r\n\x1a\n';return rgb(dest)

def mae(a,b): return float(np.abs(a.astype(np.float64)-b.astype(np.float64)).mean()/255)
def main():
    trace=static_trace()
    if '--static-only' in sys.argv[3:]:return
    source_trace()
    conv=load(ref/'conv/convergence_summary.json'); dump('prior_convergence_summary.json',conv)
    variants=[('base',False,False,False),('base_reorder',False,True,False),('direct_only',True,False,False),('direct_only_reorder',True,True,False),('direct_only_no_shadow',True,False,True),('base_no_shadow',False,False,True)]
    rows=[]; inventory=[]
    for st in trace:
        pose=st['pose'];case=out/pose;case.mkdir();xml=ref/'paired/reference/fresh'/pose/'state.xml';original_sha=sha(xml);t0=ET.parse(xml)
        old={False:rgb(ref/'paired/fresh'/pose/'mj_base.png'),True:rgb(ref/'paired/fresh'/pose/'mj_dome_off.png')}
        ldr={}
        for only,k in [(False,'base'),(True,'dome_off')]:
            with np.load(ref/'conv/fresh'/pose/(k+'_LdrColor.npz')) as z: a=z['data'][:,:,:3].astype(float)
            assert a.shape==(720,1280,3) and np.isfinite(a).all() and a.min()>=0 and a.max()<=255
            ldr[only]=a
        for label,only,swap,no_shadow in variants:
            t=copy.deepcopy(t0);w,d,e=light_parts(t); indices=[list(w).index(d),list(w).index(e)];old_i=e.get('intensity');old_shadow=d.get('castshadow')
            if only:e.set('intensity','0')
            if no_shadow:d.set('castshadow','false')
            if swap:
                children=list(w);children[indices[0]],children[indices[1]]=children[indices[1]],children[indices[0]];w[:]=children
            x=case/(label+'.xml'); t.write(x,encoding='utf-8')
            # Undo the isolated diagnostic edits and prove everything else is unchanged.
            if swap:
                children=list(w);children[indices[0]],children[indices[1]]=children[indices[1]],children[indices[0]];w[:]=children
            e.set('intensity',old_i)
            if old_shadow is None:d.attrib.pop('castshadow',None)
            else:d.set('castshadow',old_shadow)
            assert ET.tostring(t.getroot())==ET.tostring(t0.getroot())
            model=runtime_model(x);di=model['direct_index'];ei=model['dome_index'];assert np.allclose(model['light_intensity'][di],float(st['mj_direct']['intensity']))
            assert np.allclose(model['light_intensity'][ei],0 if only else float(st['mj_dome']['intensity']))
            assert bool(model['light_castshadow'][di])==(not no_shadow)
            direction_delta=angle(model['light_xdir'][di],st['xml_direction'])
            inventory.append(dict(pose=pose,variant=label,runtime=model,direct_direction_error_deg=direction_delta,requested_reorder=swap,compiled_order_changed=None if not swap else di!=next(a['runtime']['direct_index'] for a in inventory if a['pose']==pose and a['variant']==('direct_only' if only else 'base'))))
            dump('runtime_light_arrays.json',inventory)
            b=render(xml if label=='base' else x,case/(label+'.png'));equal=bool(np.array_equal(b,old[only]))
            r=dict(pose=pose,variant=label,reference_case='direct_only' if only else 'base',exact_prior_rgb=equal,delta_from_prior_rgb=mae(b,old[only]),changed_pixels=int(np.any(b!=old[only],axis=2).sum()),isaac_ldr_mae=mae(b,ldr[only]),direct_index=di,dome_index=ei,shadow_disabled=no_shadow,requested_reorder=swap,direction_error_deg=direction_delta)
            rows.append(r);dump('rows.json',rows);print(r,flush=True)
            if label in ('base','direct_only'):assert equal,'Archived control did not reproduce'
        assert sha(xml)==original_sha
    assert len(rows)==18
    summary={}
    for label,*_ in variants:
        a=[r for r in rows if r['variant']==label];summary[label]=dict(n=len(a),exact_count=sum(r['exact_prior_rgb'] for r in a),mean_delta_from_prior_rgb=float(np.mean([r['delta_from_prior_rgb'] for r in a])),mean_isaac_ldr_mae=float(np.mean([r['isaac_ldr_mae'] for r in a])))
    dump('direct_audit_summary.json',dict(variants=summary,order_control_compiled_changes=[a['compiled_order_changed'] for a in inventory if a['requested_reorder']],previous_strict_convergence_gate=conv['all_repeat_gates_pass'],physical_units_certified=False,shadow_equivalence_certified=False,current_isaac_world_direction_verified=False,approved_for_physics_alignment=False,scope='left RGB diagnostic only; no HDR readback or source changes'))
if __name__=='__main__':main()
