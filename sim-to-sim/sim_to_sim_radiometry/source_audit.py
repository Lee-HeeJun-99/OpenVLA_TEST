import os, shutil, re, json, hashlib
from pathlib import Path
out=Path(os.environ['OUT'])/'source_evidence'; out.mkdir(); records=[]
roots={'mujoco':Path(os.environ['SOURCE'])/'src/render/filament','filament':Path(os.environ['BUILD'])/'_deps/filament-src'}
for label,root in roots.items():
 for f in root.rglob('*'):
  if not f.is_file() or f.suffix not in {'.cc','.cpp','.h','.mat','.fs','.glsl','.vs'}: continue
  if label=='filament' and not any(x in f.relative_to(root).parts for x in ('shaders','src','materials','include')): continue
  if label=='filament' and not re.search(r'emiss|material|color|light|exposure|shading',f.name,re.I): continue
  if f.stat().st_size>1000000: continue
  s=f.read_text(errors='replace'); matches=[(i,l) for i,l in enumerate(s.splitlines(),1) if re.search(r'emissive|emission|srgb|linearTo|exposure|0\.3f?\b',l,re.I)]
  if not matches: continue
  dest=out/label/f.relative_to(root); dest.parent.mkdir(parents=True,exist_ok=True); shutil.copy2(f,dest)
  records.append({'file':str(dest.relative_to(out)), 'sha256':hashlib.sha256(f.read_bytes()).hexdigest(),'matches':matches})
(out/'index.json').write_text(json.dumps(records,indent=2))
