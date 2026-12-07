import sys,json,hashlib,tarfile,xml.etree.ElementTree as ET,math
from pathlib import Path
from collections import Counter
root,out=map(Path,sys.argv[1:]); reports=root/'reports/alignment'
inputs={}
def read(p):
 b=p.read_bytes(); inputs[str(p)]=hashlib.sha256(b).hexdigest(); return b
def dump(n,x): (out/n).write_text(json.dumps(x,indent=2,ensure_ascii=False,allow_nan=False))
def load(p): return json.loads(read(p))
old=reports/'a0509_optics_20261205_233041_103035'
manifest=load(old/'candidate_manifest.json')
source=load(reports/'source_audit_20261204_143432_23108'/'isaac_render_inputs.json')
archive=reports/'static_depth_v2_20261206_154208_142289.tar.gz'
with archive.open('rb') as f: digest=hashlib.file_digest(f,'sha256').hexdigest() if hasattr(hashlib,'file_digest') else hashlib.sha256(f.read()).hexdigest()
assert digest=='2c89bfbdc86d2c4e2e28af0d0ffe623906a78b6985deeb8f4add05829904f528', 'Unexpected fixed-pose archive'
inputs[str(archive)]=digest
models={k:ET.fromstring(read(old/(k+'.xml'))) for k in ('baseline','constant','tint','light')}
def inventory(tree):
 d={}
 for m in tree.findall('./asset/material'):
  d['material:'+m.get('name')]=dict(m.attrib)
 for b in tree.findall('.//body'):
  for i,g in enumerate(b.findall('geom')):
   if g.get('rgba') is not None or g.get('material') is not None:
    d[f'geom:{b.get("name")}:{g.get("name") or i}']=dict(g.attrib)
 return d
def rgba(a):
 try: return [float(x) for x in a['rgba'].split()]
 except (KeyError,TypeError,ValueError): return None
def enc(v): return [12.92*x if x<=.0031308 else 1.055*x**(1/2.4)-.055 for x in v[:3]]+v[3:]
def eq(a,b): return a is not None and b is not None and len(a)==len(b) and all(abs(x-y)<=1e-6 for x,y in zip(a,b))
inv={k:inventory(v) for k,v in models.items()}; rows=[]; pose_checks=[]
with tarfile.open(archive,'r:gz') as t:
 members=[m for m in t.getmembers() if m.isfile() and m.name.endswith('/state.xml') and '/fresh/' in '/'+m.name]
 assert len(members)==9, len(members)
 for m in sorted(members,key=lambda m:m.name):
  cur=inventory(ET.fromstring(t.extractfile(m).read())); diffs=[]
  for k in sorted(set(cur)|set(inv['tint'])):
   a=cur.get(k); b=inv['tint'].get(k)
   if a is None or b is None or any(a.get(f)!=b.get(f) for f in ('rgba','material','texture','roughness','metallic','specular','shininess')): diffs.append({'key':k,'current':a,'tint':b})
  pose_checks.append({'pose':m.name,'optical_attribute_differences':diffs})
  if not rows:
   for k,a in sorted(cur.items()):
    v=rgba(a); base=rgba(inv['baseline'].get(k,{})); constant=rgba(inv['constant'].get(k,{})); tint=rgba(inv['tint'].get(k,{})); expected=enc(base) if base is not None and all(0<=x<=1 for x in base[:3]) else None
    status='no_explicit_rgba' if v is None else 'no_baseline_reference' if base is None else 'identity_ambiguous' if eq(base,expected) and eq(v,base) else 'matches_single_encoding_of_archived_baseline' if eq(v,expected) else 'matches_archived_baseline' if eq(v,base) else 'matches_double_encoding_of_archived_baseline' if expected and eq(v,enc(expected)) else 'other'
    rows.append(dict(key=k,current=v,baseline=base,constant=constant,tint=tint,expected_single=expected,status=status,texture=a.get('texture'),material=a.get('material'),attributes=a))
dump('material_trace.json',rows); dump('pose_consistency.json',pose_checks)
# Preserve actual shader connections; do not infer links from similar names or RGB values.
prims=source['prims']; shaders=[p for p in prims if p.get('type') in ('Material','Shader')]; bindings=[{'path':p.get('path'),'bound_material':p.get('bound_material'),'relationships':p.get('relationships')} for p in prims if p.get('bound_material')]
dump('source_shader_graph.json',{'shaders':shaders,'bindings':bindings,'settings':source.get('settings'),'layers':source.get('layers')})
dump('archived_candidate_changes.json',manifest.get('changes'))
# Gather the actual conversion source from known existing packages, not broad system scans.
code={}
for folder in ('sim_to_sim_source_aligned','sim_to_sim_a0509_optics','sim_to_sim_optics_revalidate','sim_to_sim_robot_material_v2','sim_to_sim_environment_uv'):
 for p in sorted((root/folder).glob('*.py')):
  data=read(p); code[str(p.relative_to(root))]=data.decode(errors='replace')
dump('conversion_source.json',code)
dump('input_sha256.json',inputs)
dump('summary.json',{'scope':'left RGB optical provenance only; no image, depth or right camera reads; no render or model edit','poses':len(pose_checks),'material_status_counts':dict(Counter(r['status'] for r in rows)),'shader_count':len(shaders),'binding_count':len(bindings),'pose_difference_counts':[len(p['optical_attribute_differences']) for p in pose_checks],'source_to_material_mapping_certified':False,'approved_for_physics_alignment':False,'note':'Baseline XML is an intermediate, not certified source linear RGB. Texture and shader provenance require manual cross-check. Identity values cannot distinguish encoding count.'})
print((out/'summary.json').read_text())
