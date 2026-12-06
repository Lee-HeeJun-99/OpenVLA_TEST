"""Exact source-hash guarded diagnostic stage timings. No scheduling or RGB changes."""
import os,hashlib,difflib
from pathlib import Path
p=Path(os.environ['SOURCE'])/'sample/render.cc'; out=Path(os.environ['OUT'])
b=p.read_bytes(); assert hashlib.sha256(b).hexdigest()=='e573b7d3fdf8491bf33c9f8025f56ddb416a0ae95e16e9ab63799dc371335375'
s=b.decode(); t=s
def replace(a,c):
 global t
 assert t.count(a)==1,a; t=t.replace(a,c,1)
replace('  auto render_current = [&]() {\n    labels.clear();','  double profile_ms[4] = {};\n  auto render_current = [&]() {\n    const auto s2s_t0 = std::chrono::steady_clock::now();\n    labels.clear();')
replace('    const auto frame = mjrf_render(ctx.get(), &request, 1, &read_request, 1);\n    mjrf_waitForFrame(ctx.get(), frame);\n    DrawBitmapText(rgb, width, height, labels);', '''    const auto s2s_t1 = std::chrono::steady_clock::now();
    const auto frame = mjrf_render(ctx.get(), &request, 1, &read_request, 1);
    const auto s2s_t2 = std::chrono::steady_clock::now();
    mjrf_waitForFrame(ctx.get(), frame);
    const auto s2s_t3 = std::chrono::steady_clock::now();
    DrawBitmapText(rgb, width, height, labels);
    const auto s2s_t4 = std::chrono::steady_clock::now();
    profile_ms[0] = std::chrono::duration<double, std::milli>(s2s_t1-s2s_t0).count();
    profile_ms[1] = std::chrono::duration<double, std::milli>(s2s_t2-s2s_t1).count();
    profile_ms[2] = std::chrono::duration<double, std::milli>(s2s_t3-s2s_t2).count();
    profile_ms[3] = std::chrono::duration<double, std::milli>(s2s_t4-s2s_t3).count();''')
replace('      std::filesystem::rename(dir / (stem+".tmp"), dir / (stem+".rgb"));','''      {
        std::ofstream f(dir / (stem+".profile"));
        f.precision(17);
        for (double v : profile_ms) f << v << ' ';
        if (!f) mju_error("Profile write failed");
      }
      std::filesystem::rename(dir / (stem+".tmp"), dir / (stem+".rgb"));''')
bk=out/'source_backup/sample/render.cc'; bk.parent.mkdir(parents=True,exist_ok=True); bk.write_bytes(b)
(out/'profile.diff').write_text(''.join(difflib.unified_diff(s.splitlines(True),t.splitlines(True),fromfile=str(p),tofile='diagnostic'))); p.write_text(t)
