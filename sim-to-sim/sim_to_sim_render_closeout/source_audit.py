import os,re,json,hashlib
from pathlib import Path
out=Path(os.environ['OUT']); src=Path(os.environ['AUDIT_SRC']); fil=Path(os.environ['AUDIT_FILAMENT']); dest=out/'source_evidence';dest.mkdir()
pattern=re.compile(r'UV0|HasUvs|has_uvs|texcoord|requires\s*:|setDithering|setTemporalAntiAliasing|setAntiAliasing|setPostProcessing|setScreenSpaceReflections|Dithering|TemporalAntiAliasing|frameHistory|temporalNoise|jitter',re.I)
report=[]
for label,base,dirs in [('mujoco',src,['src/render/filament','sample/render.cc']),('filament',fil,['filament/include/filament/VertexBuffer.h','filament/include/filament/View.h','filament/src/details/View.cpp','filament/src/details/Renderer.cpp','filament/src/details/RenderableManager.cpp','filament/src/PostProcessManager.cpp'])]:
 for d in dirs:
  q=base/d
  for f in ([q] if q.is_file() else sorted(q.rglob('*'))):
   if not f.is_file() or f.suffix not in ('.cc','.cpp','.h','.mat','.glsl','.inc'):continue
   data=f.read_bytes(); lines=data.decode(errors='replace').splitlines(); hits=[i for i,l in enumerate(lines) if pattern.search(l)]
   if not hits:continue
   rel=f.relative_to(base); target=dest/label/rel;target.parent.mkdir(parents=True,exist_ok=True);target.write_bytes(data)
   report.append(dict(file=str(Path(label)/rel),sha256=hashlib.sha256(data).hexdigest(),matches=[dict(line=i+1,text=lines[i]) for i in hits]))
(out/'source_matches.json').write_text(json.dumps(report,indent=2));print('source files collected:',len(report))
