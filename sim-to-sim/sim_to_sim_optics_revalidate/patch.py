import os,json,hashlib,difflib
from pathlib import Path
src=Path(os.environ['SOURCE']); out=Path(os.environ['OUT']); config=json.loads(Path(__file__).with_name('targets.json').read_text())
def edit(s,a,b):
 assert s.count(a)==1, a
 return s.replace(a,b,1)
changes={}
for rel,h in config['source_hashes'].items():
 p=src/rel; raw=p.read_bytes(); assert hashlib.sha256(raw).hexdigest()==h, f'Source mismatch: {p}'
 s=raw.decode(); t=s
 if p.name=='scene_view.cc':
  t=edit(t,'#include <cstdint>','#include <cstdint>\n#include <cstdlib>\n#include <cstdio>\n#include <cstring>')
  t=edit(t,'  main_view_->setVisibleLayers(0xff, kLayerMask_All);','''  main_view_->setVisibleLayers(0xff, kLayerMask_All);
  const char* s2s_dither = std::getenv("S2S_DITHER_OFF");
  if (s2s_dither && std::strcmp(s2s_dither, "1") == 0) {
    main_view_->setDithering(filament::Dithering::NONE);
  }
  std::fprintf(stderr, "S2S_DITHER_EFFECTIVE=%d TAA=%d\\n",
      static_cast<int>(main_view_->getDithering()),
      static_cast<int>(main_view_->getTemporalAntiAliasingOptions().enabled));''')
 else:
  t=edit(t,'#include <cstdint>','#include <cstdint>\n#include <cstdlib>\n#include <cstring>\n#include <cstdio>')
  names=',\n      '.join(json.dumps(n) for n in config['meshes'])
  t=edit(t,'  const bool has_uvs = HasUvs(model, id, mesh_type);','''  bool has_uvs = HasUvs(model, id, mesh_type);
  const char* s2s_uv = std::getenv("S2S_UV_FALLBACK");
  if (!has_uvs && mesh_type == MeshType::kNormal && s2s_uv &&
      std::strcmp(s2s_uv, "1") == 0) {
    const char* name = mj_id2name(model, mjOBJ_MESH, id);
    const char* targets[] = {'''+names+'''};
    if (name) for (const char* target : targets) {
      if (std::strcmp(name, target) == 0) {
        has_uvs = true;  // FillMeshBuffer already supplies (0,0) without UVs.
        std::fprintf(stderr, "S2S_UV_FALLBACK=%s\\n", name);
        break;
      }
    }
  }''')
 changes[rel]=(s,t)
for rel,(s,t) in changes.items():
 p=out/'source_backup'/rel; p.parent.mkdir(parents=True,exist_ok=True); p.write_text(s)
(out/'patch.diff').write_text(''.join(''.join(difflib.unified_diff(s.splitlines(True),t.splitlines(True),fromfile=rel,tofile=rel)) for rel,(s,t) in changes.items()))
for rel,(s,t) in changes.items(): (src/rel).write_text(t)
# Additional independent optics probes. Preserve the original backup from factorial patch.
rel='src/render/filament/core/scene_view.cc'; p=src/rel; s=p.read_text(); t=s
needle='  main_view_->setCamera(camera_);'
t=edit(t,needle,needle+'''\n  const char* s2s_camera = std::getenv("S2S_CAMERA_SOURCE_EXPOSURE");
  if (s2s_camera && std::strcmp(s2s_camera, "1") == 0) {
    camera_->setExposure(5.0f, 1.0f / 50.0f, 100.0f);
  }
  std::fprintf(stderr, "S2S_CAMERA aperture=%g shutter=%g iso=%g\\n",
      camera_->getAperture(), camera_->getShutterSpeed(), camera_->getSensitivity());''')
t=edit(t,'  auto color_grading = ToBuilder(color_grading_options_)','''  const char* s2s_cg = std::getenv("S2S_CG_FIX");
  const bool s2s_use_new = s2s_cg && std::strcmp(s2s_cg, "1") == 0;
  std::fprintf(stderr, "S2S_CG requested=%g previous=%g use_new=%d\\n",
      opts.exposure, color_grading_options_.exposure, static_cast<int>(s2s_use_new));
  auto color_grading = ToBuilder(s2s_use_new ? opts : color_grading_options_)''')
p.write_text(t)
(out/'optics_patch.diff').write_text(''.join(difflib.unified_diff(s.splitlines(True),t.splitlines(True),fromfile=rel,tofile=rel)))
