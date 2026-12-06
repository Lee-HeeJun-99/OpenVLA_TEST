"""Source evidence inventory; never infer unrecorded shader defaults or runtime BRDF equality."""
import os,json,re,xml.etree.ElementTree as E
from pathlib import Path
r=Path(os.environ['REF']); out=Path(os.environ['ROOT']); source=Path(os.environ['SOURCE']); isaac=json.loads((r/'isaac_audit/isaac_source.json').read_text())['prims']; mj=E.parse(out/'tint.xml').getroot()
shaders={p:x['attrs'] for p,x in isaac.items() if x['type']=='Shader'}
materials={m.get('name'):m.attrib for m in mj.findall('./asset/material')}
robot={p:a for p,a in shaders.items() if p.startswith('/World/a0509/') and a.get('info:mdl:sourceAsset:subIdentifier')=='OmniPBR'}
robot_mj={k:v for k,v in materials.items() if k.startswith('source_robot_')}
fields=('roughness','metallic','reflection','specular','ior','normal','opacity','emission')
robot_fields={p:{k:v for k,v in a.items() if any(f in k.lower() for f in fields)} for p,a in robot.items()}
scene={}
for name,src,mjname in [('table','TableLightOak','source_uv_Top'),('floor','ArtificialTurf','source_uv_floor')]:
 a=shaders[f'/World/Environment/Looks/{src}/PreviewSurface']; b=materials[mjname]
 scene[name]=dict(source=a,mujoco=b,roughness_config_error=abs(float(a['inputs:roughness'])-float(b['roughness'])),metallic_config_error=abs(float(a['inputs:metallic'])-float(b['metallic'])),specular_semantics_verified=False)
# Preserve exact source excerpts from renderer and MDL, not guessed defaults.
excerpts=[]
paths=list((source/'src/render/filament').rglob('*.cc'))
mdl={a.get('info:mdl:sourceAsset',{}).get('resolved') for a in robot.values() if isinstance(a.get('info:mdl:sourceAsset'),dict)}
paths+= [Path(p) for p in sorted(mdl) if p and Path(p).is_file()]
rx=re.compile(r'roughness|metallic|reflectance|specularColor|specular|index.of.refraction|baseColorFactor|nearPlane|farPlane',re.I)
for p in paths:
 try: lines=p.read_text(errors='replace').splitlines()
 except OSError: continue
 matches=[dict(line=i+1,text=line.strip()) for i,line in enumerate(lines) if rx.search(line)]
 if matches: excerpts.append(dict(path=str(p),matches=matches[:300],total_matches=len(matches)))
report=dict(isaac_robot_shaders=len(robot),mj_robot_materials=len(robot_mj),source_robot_fields=robot_fields,mj_robot_materials_config=robot_mj,environment=scene,source_excerpts=excerpts,camera_config=json.loads((r/'static_checks.json').read_text())['G07_CONFIG'],scope='Inventory only. Unauthored MDL parameters, shader connections, and actual BRDF/clip behavior require independent runtime tests.',physical_equivalence=False)
(out/'material_inventory.json').write_text(json.dumps(report,indent=2)); print('source OmniPBR shaders',len(robot),'MJ robot materials',len(robot_mj),'source excerpt files',len(excerpts))
