import os,json,hashlib,difflib
from pathlib import Path
src=Path(os.environ['SOURCE']); out=Path(os.environ['OUT'])
def replace(s,a,b):
 assert s.count(a)==1,(a,s.count(a)); return s.replace(a,b,1)
for rel,h in json.loads(Path(__file__).with_name('float_hashes.json').read_text()).items():
 p=src/rel; raw=p.read_bytes(); assert hashlib.sha256(raw).hexdigest()==h,rel
 s=raw.decode(); t=s
 if p.name=='texture.cc':
  t=replace(t,'#include <cstring>','#include <cstring>\n#include <cstdlib>')
  t=replace(t,'  builder.format(GetTextureInternalFormat(config_));','''  builder.format(flags.color_attachment && config_.format == mjPIXEL_FORMAT_RGB8 &&
                 std::getenv("S2S_FLOAT_TARGET") ? filament::Texture::InternalFormat::RGBA16F :
                 GetTextureInternalFormat(config_));''')
 elif p.name=='render_target.cc':
  t=replace(t,'#include <cstdint>','#include <cstdint>\n#include <cstdlib>')
  t=replace(t,'      expected_num_bytes = width_ * height_ * 3;','''      expected_num_bytes = width_ * height_ * 3;
      if (std::getenv("S2S_FLOAT_TARGET")) {
        format = filament::backend::PixelDataFormat::RGBA;
        type = filament::backend::PixelDataType::FLOAT;
        expected_num_bytes = size_t(width_) * height_ * 4 * sizeof(float);
      }''')
 else:
  t=replace(t,'  // prepare output buffer\n  vector<unsigned char> rgb(width * height * 3);','''  // Diagnostic float output; do not run overlays or PNG encoding on this buffer.
  const bool float_target = std::getenv("S2S_FLOAT_TARGET") != nullptr;
  if (float_target) request.enable_post_processing = false;
  if (float_target && std::getenv("S2S_PERSIST_DIR")) mju_error("Float diagnostic is single frame only");
  vector<unsigned char> rgb(float_target ? size_t(width)*height*4*sizeof(float) : size_t(width)*height*3);''')
  t=replace(t,'  read_request.num_bytes = width * height * 3;','  read_request.num_bytes = rgb.size();')
  t=replace(t,'    DrawBitmapText(rgb, width, height, labels);','    if (!float_target) DrawBitmapText(rgb, width, height, labels);')
  t=replace(t,'  // encode and write PNG','''  if (std::getenv("S2S_FLOAT_TARGET")) {
    if (opt.backend != "filament") return EXIT_FAILURE;
    std::ofstream f(output_file, std::ios::binary);
    f.write(reinterpret_cast<const char*>(rgb.data()), rgb.size());
    f.close();
    return f ? EXIT_SUCCESS : EXIT_FAILURE;
  }
  // encode and write PNG''')
 b=out/'source_backup'/rel; b.parent.mkdir(parents=True,exist_ok=True); b.write_bytes(raw)
 (out/(p.name+'.diff')).write_text(''.join(difflib.unified_diff(s.splitlines(True),t.splitlines(True),fromfile=rel,tofile=rel)))
 p.write_text(t)
# Additional physical camera shutter sweep on top of the independently verified optics patch.
p=src/'src/render/filament/core/scene_view.cc'; s=p.read_text(); t=replace(s,'    camera_->setExposure(5.0f, 1.0f / 50.0f, 100.0f);','''    const char* shutter = std::getenv("S2S_SHUTTER_SECONDS");
    camera_->setExposure(5.0f, shutter ? std::strtof(shutter, nullptr) : 1.0f / 50.0f, 100.0f);'''); p.write_text(t)
