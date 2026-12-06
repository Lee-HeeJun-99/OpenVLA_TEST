import os,json,subprocess,xml.etree.ElementTree as E
from pathlib import Path
import numpy as np
import mujoco as mj
from PIL import Image
out=Path(os.environ['OUT']); manifest=json.loads((out/'candidate_manifest.json').read_text()); rows=[]
for capture in ('capture_a','capture_b'):
 cap=out/capture; cfg=json.loads((cap/'paired_states.json').read_text()); row=cfg['rows'][0]; a=np.asarray(Image.open(cap/'isaac_0.png').convert('RGB')); hp=cap/'isaac_0_hdr.npz'; ih=np.load(hp)['data'][:,:,:3].astype(np.float32) if hp.exists() else None
 for variant,model in manifest['models'].items():
  m=mj.MjModel.from_xml_path(model); d=mj.MjData(m)
  def ident(k,n):
   i=mj.mj_name2id(m,k,n); assert i>=0,n; return i
  J=mj.mjtObj.mjOBJ_JOINT; cam=ident(mj.mjtObj.mjOBJ_CAMERA,'left_Camera'); home=ident(mj.mjtObj.mjOBJ_KEY,'home'); qa=m.jnt_qposadr[[ident(J,n) for n in cfg['names']]]; va=m.jnt_dofadr[[ident(J,n) for n in cfg['names']]]
  for phase in ('pre','post'):
   s=row[phase]; mj.mj_resetDataKeyframe(m,d,home); d.qpos[qa]=s['qpos']; d.qvel[va]=s['qvel']
   for n,(p,q) in s['objects'].items():
    adr=m.jnt_qposadr[ident(J,n+'_free')]; d.qpos[adr:adr+7]=np.r_[p,np.asarray(q)/np.linalg.norm(q)]
   mj.mj_forward(m,d); T=np.asarray(s['camera_matrix']); R=d.cam_xmat[cam].reshape(3,3); angle=float(np.degrees(np.arccos(np.clip((np.trace(T[:3,:3].T@R)-1)/2,-1,1))))
   root=E.parse(model); key=root.find('.//key[@name="home"]'); key.set('qpos',' '.join(map(str,d.qpos))); key.set('qvel',' '.join(map(str,d.qvel)))
   stem=out/f'{capture}_{variant}_{phase}'; xml=stem.with_suffix('.xml'); root.write(xml,encoding='utf-8')
   def render(dest,float_mode=False,xml_path=xml):
    env=dict(os.environ); env.pop('S2S_PERSIST_DIR',None); env.pop('S2S_FLOAT_TARGET',None)
    if float_mode: env['S2S_FLOAT_TARGET']='1'
    with Path(str(dest)+'.log').open('w') as f: subprocess.run([os.environ['RENDER'],str(xml_path),str(dest),'--backend=filament','--camera=left_Camera','--width=1280','--height=720','--key=home','--steps=0','--geomgroup=111000'],env=env,stdout=f,stderr=subprocess.STDOUT,check=True,timeout=180)
   png=stem.with_suffix('.png'); raw=stem.with_suffix('.raw'); render(png); render(raw,True)
   b=np.asarray(Image.open(png).convert('RGB')); h=np.fromfile(raw,np.float32); assert h.size==720*1280*4; h=h.reshape(720,1280,4); assert np.isfinite(h).all(); np.savez_compressed(stem.with_suffix('.npz'),data=h); raw.unlink()
   w=np.array([.2126,.7152,.0722]); rec=dict(capture=capture,variant=variant,phase=phase,camera_position_error_m=float(np.linalg.norm(T[:3,3]-d.cam_xpos[cam])),camera_rotation_error_deg=angle,isaac_luma=float((a@w).mean()),mujoco_luma=float((b@w).mean()),rgb_mae=float(np.abs(a.astype(float)-b).mean()/255),mj_hdr_max=float(h[:,:,:3].max()),hdr_mae=float(np.abs(ih-h[:,:,:3]).mean()) if ih is not None else None,isaac_hdr_mean=float(ih.mean()) if ih is not None else None,mj_hdr_mean=float(h[:,:,:3].mean()))
   # Compare same candidate with ACES separately, never select tone map by pixel error.
   if True:
    c=root.find('custom'); assert c is not None; existing=c.find('text[@name="filament.cg.tone_mapping"]'); c.remove(existing) if existing is not None else None; E.SubElement(c,'text',name='filament.cg.tone_mapping',data='aces'); ax=Path(str(stem)+'_aces.xml'); root.write(ax,encoding='utf-8'); ap=Path(str(stem)+'_aces.png'); render(ap,False,ax); ac=np.asarray(Image.open(ap).convert('RGB')); rec['aces_rgb_mae']=float(np.abs(a.astype(float)-ac).mean()/255); rec['aces_luma']=float((ac@w).mean())
   rows.append(rec); (out/'pair_summary.json').write_text(json.dumps(rows,indent=2)); print(rec,flush=True)
