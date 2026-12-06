import os,json,re,hashlib,ast,xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
import mujoco as mj
out=Path(os.environ['OUT']); src=Path(os.environ['SOURCE']); root=ET.parse(src).getroot(); m=mj.MjModel.from_xml_path(str(src)); rows=json.loads((out/'bindings.json').read_text()); asset=root.find('asset')
report={'rows':[],'defaults':{},'physics_steps':0,'limitations':['Only literal and float(literal) MDL defaults accepted; other expressions unresolved','PBR BRDF equivalence not established','No RGB fitting','DisplayColor-only objects unchanged']}
def defaults(path):
 if path in report['defaults']: return report['defaults'][path]['values']
 p=Path(path); raw=p.read_bytes(); text=raw.decode('utf-8'); text=re.sub(r'/\*.*?\*/|//[^\n]*','',text,flags=re.S)
 match=re.search(r'\bexport\s+material\s+OmniPBR\s*\(',text); vals={}; evidence={}
 if match:
  start=match.end(); depth=1; end=start
  for end in range(start,len(text)):
   if text[end]=='(': depth+=1
   elif text[end]==')': depth-=1
   if depth==0: break
  params=text[start:end]
  for key in ('reflection_roughness_constant','metallic_constant','enable_emission','enable_opacity'):
   hit=re.search(r'\b(?:uniform\s+)?(?:float|bool)\s+'+key+r'\s*=\s*(?:float\s*\(\s*([-+0-9.eE]+)\s*\)|([-+0-9.eE]+|true|false))\s*(?=,|\[\[|$)',params)
   if hit:
    v=hit.group(1) or hit.group(2); vals[key]=v=='true' if v in ('true','false') else float(v); evidence[key]=hit.group(0).strip()
  (out/'OmniPBR_parameters.txt').write_text(params)
 report['defaults'][path]={'sha256':hashlib.sha256(raw).hexdigest(),'values':vals,'evidence':evidence};return vals
by={r['geom']:r for r in rows}; applied=0
for g in root.iter('geom'):
 name=g.get('name'); i=mj.mj_name2id(m,mj.mjtObj.mjOBJ_GEOM,name) if name else -1
 if i<0 or name not in by or m.geom_group[i]>=3 or m.geom_rgba[i,3]<=0: continue
 r=dict(by[name]);report['rows'].append(r);r['status']='UNRESOLVED'
 if r.get('error') or r.get('subidentifier')!='OmniPBR' or not r.get('mdl'): continue
 if m.geom_contype[i] or m.geom_conaffinity[i] or m.geom_matid[i]>=0: r['reason']='not unbound visual-only geom';continue
 try: defs=defaults(r['mdl'])
 except Exception as e: r['reason']=repr(e);continue
 inputs=r['inputs']
 def resolve(k):
  a=inputs.get(k)
  if a is not None: return None if a['connected'] else a['value']
  return defs.get(k)
 rough=resolve('reflection_roughness_constant'); metal=resolve('metallic_constant'); color=resolve('diffuse_color_constant')
 if not isinstance(rough,(int,float)) or not isinstance(metal,(int,float)) or not 0<=rough<=1 or not 0<=metal<=1: r['reason']='unresolved scalar defaults';continue
 if resolve('enable_emission') is not False or resolve('enable_opacity') is not False: r['reason']='emission or opacity unresolved/active';continue
 if isinstance(color,str):
  try: color=list(ast.literal_eval(color))
  except (ValueError,SyntaxError,TypeError): color=None
 if not isinstance(color,list) or len(color)!=3 or not np.allclose(color,m.geom_rgba[i,:3],atol=1e-6,rtol=0): r['reason']='source color differs from existing geom; not overwritten';continue
 mat='source_robot_'+name; rgba=' '.join(str(float(v)) for v in m.geom_rgba[i]); ET.SubElement(asset,'material',name=mat,rgba=rgba,roughness=str(rough),metallic=str(metal));g.set('material',mat);g.attrib.pop('rgba',None);r.update(status='APPLIED',roughness=rough,metallic=metal,material_name=mat); applied+=1
report['applied']=applied;report['unresolved']=len(report['rows'])-applied
path=out/'candidate.xml';ET.ElementTree(root).write(path,encoding='utf-8'); c=mj.MjModel.from_xml_path(str(path))
for n in ('body_mass','body_inertia','body_ipos','body_iquat','body_pos','body_quat','jnt_range','jnt_axis','geom_friction','geom_contype','geom_conaffinity','geom_pos','geom_quat','geom_size','geom_group','geom_margin','geom_gap','geom_solref','geom_solimp','actuator_gainprm','actuator_biasprm','actuator_ctrlrange','cam_pos','cam_quat','cam_fovy','key_qpos','key_ctrl','light_intensity','light_pos','light_dir','tex_data'):
 assert np.array_equal(getattr(c,n),getattr(m,n)),n
assert c.opt.timestep==m.opt.timestep and np.array_equal(c.opt.gravity,m.opt.gravity)
for r in report['rows']:
 if r['status']=='APPLIED':
  i=mj.mj_name2id(c,mj.mjtObj.mjOBJ_GEOM,r['geom']); j=c.geom_matid[i];assert j>=0 and np.allclose(c.mat_rgba[j],m.geom_rgba[i]) and np.isclose(c.mat_roughness[j],r['roughness']) and np.isclose(c.mat_metallic[j],r['metallic'])
report['physics_arrays_unchanged']=True;report['environment_approved']=False
(out/'robot_material_report.json').write_text(json.dumps(report,indent=2));print('applied',applied,'unresolved',report['unresolved'])
