"""Patch only the isolated official 3.15.0 source tree; fail on unexpected layout."""
import sys
from pathlib import Path
p=Path(sys.argv[1]); s=p.read_text()
def replace(a,b):
 global s
 if s.count(a)!=1: raise RuntimeError('Unexpected upstream layout: '+a[:100])
 s=s.replace(a,b,1)
replace('#include <ios>', '#include <ios>\n#include <iostream>\n#include <chrono>')
# Move scene updates from one-shot initialization into the request loop.
a=s.index('  // update scene components',s.index('static vector<unsigned char> RenderFilament('))
b=s.index('  // create render target',a)
s=s[:a]+'''  mjrRect viewport = {0, 0, width, height};
  mjvCamera cam_copy = cam;
  model_renderables->SetOptions(opt);
'''+s[b:]
# request camera is refreshed on every request below, after forward kinematics.
a=s.index('  // render and wait for frame',s.index('static vector<unsigned char> RenderFilament('))
b=s.index('  // clear decorations before destroying scene',a)
s=s[:a]+'''  const char* batch_dir = std::getenv("S2S_PERSIST_DIR");
  auto render_current = [&]() {
    labels.clear();
    model_lights->Update(d);
    model_renderables->Update(d);
    cam_copy = cam;
    model_decorations->Update(d, &opt, nullptr, &cam_copy, viewport, draw_text);
    request.camera = mjv_camera2GLCamera(m, d, &cam);
    const auto frame = mjrf_render(ctx.get(), &request, 1, &read_request, 1);
    mjrf_waitForFrame(ctx.get(), frame);
    DrawBitmapText(rgb, width, height, labels);
  };
  if (!batch_dir) {
    render_current();
  } else {
    const std::filesystem::path dir(batch_dir);
    // The ready file is created only after GPU context, scene and target exist.
    std::ofstream(dir / "ready").put('1');
    int id;
    while (std::cin >> id) {
      if (id < 0) break;
      mj_resetData(m, d);
      auto read = [&](mjtNum* dst, int n) {
        for (int i = 0; i < n; ++i) {
          if (!(std::cin >> dst[i])) mju_error("Incomplete snapshot input");
        }
      };
      read(&d->time, 1);
      read(d->qpos, m->nq);
      read(d->qvel, m->nv);
      read(d->ctrl, m->nu);
      read(d->act, m->na);
      read(d->mocap_pos, 3*m->nmocap);
      read(d->mocap_quat, 4*m->nmocap);
      mj_forward(m, d);
      const auto start = std::chrono::steady_clock::now();
      render_current();
      const double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();
      const auto stem = std::to_string(id);
      {
        std::ofstream f(dir / (stem+".tmp"), std::ios::binary);
        f.write(reinterpret_cast<const char*>(rgb.data()), rgb.size());
        if (!f) mju_error("RGB write failed");
      }
      {
        std::ofstream f(dir / (stem+".seconds"));
        f.precision(17); f << elapsed;
        if (!f) mju_error("Timing write failed");
      }
      std::filesystem::rename(dir / (stem+".tmp"), dir / (stem+".rgb"));
    }
  }

'''+s[b:]
replace('  // encode and write PNG','  if (std::getenv("S2S_PERSIST_DIR")) return EXIT_SUCCESS;\n  // encode and write PNG')
p.write_text(s)
