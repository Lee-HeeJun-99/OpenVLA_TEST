# Source-location evidence only; never execute VLA, inspect weights, or scan data files.
import os,re,subprocess,json,hashlib
from pathlib import Path
out=Path(os.environ['OUT']);work=Path(os.environ['WORK_DIR']);app=Path(os.environ['ISAAC_A0509_ROOT'])/'app';source=Path(os.environ['SOURCE']); roots=[];files=set();statuses=[]
for d in (work,Path(os.environ['ISAAC_A0509_ROOT'])):
 try:
  r=Path(subprocess.check_output(['git','-C',str(d),'rev-parse','--show-toplevel'],text=True,stderr=subprocess.DEVNULL).strip());
  if r in roots:continue
  roots.append(r); tracked=subprocess.check_output(['git','-C',str(r),'ls-files','-z']).decode().split('\0');
  for n in tracked:
   p=r/n
   if p.suffix.lower() in ('.py','.sh','.cpp','.cc','.h') and not ('sim_to_sim_' in n or '/reports/' in '/'+n or '/tools/' in '/'+n):files.add(p)
  statuses.append({'root':str(r),'head':subprocess.check_output(['git','-C',str(r),'rev-parse','HEAD'],text=True).strip(),'tracked_count':len(tracked)-1})
 except (OSError,subprocess.CalledProcessError) as e:statuses.append({'root':str(d),'error':str(e)})
if app.is_dir():files.update(p for p in app.rglob('*.py') if p.is_file())
for p in [source/'sample/render.cc',source/'src/render/filament/core/scene_view.cc',source/'src/render/filament/support/model_lights.cc']:
 if p.is_file():files.add(p)
pat=re.compile(r'left_Camera|left_camera|right_Camera|right_camera|image_primary|pixel_values|AutoProcessor|image_processor|predict_action|center_crop|resize|action_chunk|num_open_loop_steps|control_freq|camera_freq|frustum_near|frustum_far|SetupCamera|setProjection|distortion|get_rgba|get_rgb|rendering_frame|rendering_time|observation_horizon|unnorm_key',re.I)
# Narrow to source code with camera, VLA, or renderer relevance; no env/config secrets or credentials.
relevant=re.compile(r'left_Camera|left_camera|right_Camera|right_camera|image_primary|pixel_values|AutoProcessor|predict_action|action_chunk|frustum_near|SetupCamera|rendering_frame',re.I)
rows=[]
for p in sorted(files):
 try:
  if p.is_symlink() or not p.is_file() or p.stat().st_size>1_000_000:continue
  raw=p.read_bytes();s=raw.decode('utf-8',errors='replace');
  if not relevant.search(s):continue
  lines=s.splitlines(); hits=[i for i,l in enumerate(lines) if pat.search(l)]
  # Omit source lines with obvious credential literals; preserve file and line locations.
  records=[]
  for i in hits:
   context=[]
   for n in range(max(0,i-2),min(len(lines),i+3)):
    l=lines[n]
    if re.search(r'api[_-]?key|password|secret|access[_-]?token|authorization|bearer',l,re.I):l='[credential-like line omitted]'
    context.append({'line':n+1,'text':l[:500]})
   records.append({'line':i+1,'context':context})
  rows.append({'file':str(p),'sha256':hashlib.sha256(raw).hexdigest(),'hits_total':len(hits),'hits':records[:180],'truncated':len(hits)>180})
 except OSError:continue
(out/'source_route_evidence.json').write_text(json.dumps({'roots':statuses,'files_examined':len(files),'matches':rows,'scope':'source locations only; actual active launch path and tensor behavior not certified'},indent=2))
print('Source candidates:',len(rows),'of',len(files))
