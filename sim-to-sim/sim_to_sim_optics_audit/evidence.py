import os,re
from pathlib import Path
out=Path(os.environ['OUT']); src=Path(os.environ['SOURCE']); f=Path(os.environ['BUILD'])/'_deps/filament-src'
paths=[src/'src/render/filament/core'/x for x in ['scene_view.cc','light.cc','texture.cc','color_grading_options.h']]+[src/'src/render/filament/support/model_lights.cc',f/'filament/include/filament/Camera.h',f/'filament/include/filament/LightManager.h',f/'filament/include/filament/IndirectLight.h',f/'filament/src/details/Camera.cpp',f/'filament/src/details/LightManager.cpp',f/'filament/src/details/IndirectLight.cpp',f/'filament/include/filament/ColorGrading.h']
for i,p in enumerate(paths):
 if p.is_file(): (out/f'evidence_{i}_{p.name}').write_bytes(p.read_bytes())
 else: print('not found',p)
