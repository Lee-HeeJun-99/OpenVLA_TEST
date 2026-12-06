import os,json,copy,xml.etree.ElementTree as E
from pathlib import Path
import numpy as np
import mujoco as mj
from PIL import Image
here=Path(__file__).parent; src=Path(os.environ['CANDIDATE']); out=Path(os.environ['VISUAL_MODEL']); report=Path(os.environ['VISUAL_REPORT']); images=Path(os.environ['VISUAL_IMAGES'])
ref=json.loads((here/'reference.json').read_text()); prim={p['path']:p for p in ref['prims']}; probe=json.loads((here/'isaac_probe.json').read_text()); smoke=json.loads((here/'isaac_smoke.json').read_text()); manifest=json.loads((src.parent/'meshes/manifest.json').read_text())
root=E.parse(src).getroot(); asset=root.find('asset'); world=root.find('worldbody'); notes=[]
def fmt(v): return ' '.join(str(float(x)) for x in v)
def color(p):
 bindings=p.get('relationships',{}).get('material:binding',[])
 for b in bindings:
  for k,v in prim.items():
   if k.startswith(b+'/') and 'inputs:diffuse_color_constant' in v['attributes']: return v['attributes']['inputs:diffuse_color_constant']
 return None
# Retain source collision geometry and all joint/dynamics settings. Split visual meshes only.
for entry in manifest:
 if entry['mode']!='visuals': continue
 name=entry['name']; path=entry['path']; node=next((b for b in root.iter('body') if b.find(f"geom[@name='{name}']") is not None),None)
 if node is None: raise ValueError(name)
 geom=node.find(f"geom[@name='{name}']"); subsets=[v for k,v in prim.items() if k.startswith(path+'/') and v['type']=='GeomSubset']
 if not subsets:
  c=color(prim[path]);
  if c is not None: geom.set('rgba',fmt([*c,1]))
  continue
 obj=Path(entry['file']); obj=obj if obj.is_absolute() else src.parent/obj
 lines=obj.read_text().splitlines(); vs=[s for s in lines if s.startswith('v ')]; fs=[s for s in lines if s.startswith('f ')]
 if entry['nontri_faces']!=0: notes.append(f'{name}: nontriangular source, skipped'); continue
 assigned=set(); groups=[]
 for s in subsets:
  ids=set(s['attributes']['indices']); c=color(s)
  if assigned & ids or min(ids,default=0)<0 or max(ids,default=-1)>=len(fs): raise ValueError('invalid subset '+s['path'])
  assigned |= ids; groups.append((ids,c,s['path']))
 if len(assigned)<len(fs): groups.append((set(range(len(fs)))-assigned,color(prim[path]),'unassigned'))
 node.remove(geom)
 for i,(ids,c,label) in enumerate(groups):
  if not ids: continue
  nn=f'{name}_mat{i}'; f=out/(nn+'.obj')
  faces=[[int(x.split('/')[0]) for x in fs[j].split()[1:]] for j in sorted(ids)]; used=sorted(set(x for face in faces for x in face)); mapping={x:i+1 for i,x in enumerate(used)}
  f.write_text('\n'.join([vs[x-1] for x in used]+['f '+' '.join(str(mapping[x]) for x in face) for face in faces])+'\n')
  E.SubElement(asset,'mesh',name=nn,file=str(f)); g=copy.deepcopy(geom); g.set('name',nn);g.set('mesh',nn)
  if c is not None: g.set('rgba',fmt([*c,1]))
  node.append(g); notes.append(f'{nn}: {label}, faces={len(ids)}, color={c}')
# USD ground visual extent is 50 x 50 m. Keep collision plane unchanged except visual extent.
floor=world.find("geom[@name='floor']"); floor.set('size','25 25 .1'); floor.set('rgba','1 1 1 1')
texdir=Path(os.environ['ISAAC_A0509_ROOT'])/'assets/a0509_urdf/USD/version_1/textures'
for name,file,repeat,tint,target in [('turf','artificial_turf_albedo.png','100 100',[.25,.27,.24],'floor'),('oak','table_beech_albedo.png','1 1',[.83,.44,.44],'Top')]:
 p=texdir/file; assert p.is_file(),p
 E.SubElement(asset,'texture',name=name,type='2d',file=str(p)); E.SubElement(asset,'material',name=name,texture=name,texrepeat=repeat,rgba=fmt([*tint,1]),specular='0.1',shininess='0.1'); g=world.find(f"geom[@name='{target}']");g.set('material',name);g.set('rgba','1 1 1 1')
visual=root.find('visual'); E.SubElement(visual,'rgba',haze='.75 .77 .8 1'); E.SubElement(asset,'texture',name='sky',type='skybox',builtin='flat',rgb1='.75 .77 .8',width='64',height='64')
# Direction from USD; intensity/ambient are provisional cross-renderer choices.
light=world.find('light'); R=np.array(prim['/World/Environment/Lighting/KeyLight']['world_matrix_row_vector']); light.set('dir',fmt(-R[2,:3]));light.set('diffuse','1 .94 .84');light.set('ambient','.25 .27 .3');light.set('castshadow','true')
# Existing mesh paths may be relative to the original XML.
for m in asset.findall('mesh'):
 f=Path(m.get('file')); m.set('file',str(f if f.is_absolute() else src.parent/f))
modelpath=out/'scene.xml'; E.indent(root); E.ElementTree(root).write(modelpath,encoding='unicode'); (report/'scene.xml').write_text(modelpath.read_text()); (report/'materials.json').write_text(json.dumps(notes,indent=2))
# Static snapshot only: use observed qpos and base pose, never bake transient base drift into model.
m=mj.MjModel.from_xml_path(str(modelpath)); d=mj.MjData(m); mj.mj_resetDataKeyframe(m,d,0)
for n,q in zip(probe['joint_names'],probe['qpos']):
 j=mj.mj_name2id(m,mj.mjtObj.mjOBJ_JOINT,n); assert j>=0; d.qpos[m.jnt_qposadr[j]]=q
base=mj.mj_name2id(m,mj.mjtObj.mjOBJ_BODY,'base'); T=np.asarray(probe['usd_world_matrices_column']['/World/a0509/base']); m.body_pos[base]=T[:3,3]; quat=np.zeros(4); mj.mju_mat2Quat(quat,np.ascontiguousarray(T[:3,:3]).ravel());m.body_quat[base]=quat
for k,v in smoke['target_cube_selection_checks'].items():
 n=v['prim_path'].rsplit('/',1)[-1]; b=mj.mj_name2id(m,mj.mjtObj.mjOBJ_BODY,n); assert b>=0; j=m.body_jntadr[b]; a=m.jnt_qposadr[j];d.qpos[a:a+3]=v['position_m']; d.qpos[a+3:a+7]=v['quaternion_wxyz']
mj.mj_forward(m,d)
results={}
with mj.Renderer(m,height=720,width=1280) as r:
 for n in ['left_Camera','right_Camera']:
  r.update_scene(d,camera=n); rgb=r.render(); Image.fromarray(rgb).save(images/(n+'.png')); i=mj.mj_name2id(m,mj.mjtObj.mjOBJ_CAMERA,n); T=np.asarray(probe['usd_world_matrices_column']['/World/a0509/link_6/tool0/'+n]); results[n]={'position_error_mm':float(np.linalg.norm(d.cam_xpos[i]-T[:3,3])*1000),'rgb_std':float(rgb.std())}
(report/'result.json').write_text(json.dumps({'status':'VISUAL_CANDIDATE_ONLY','camera':results,'model':str(modelpath),'base_alignment':'runtime snapshot only','lighting':'approximate'},indent=2)); print(results)
