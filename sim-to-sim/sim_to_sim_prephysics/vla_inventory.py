"""Read-only source inventory; never import/execute a discovered VLA entry or model."""
import os,re,json,hashlib
from pathlib import Path
out=Path(os.environ['OUT']); bundle=Path(os.environ['WORK_DIR']).parents[1]; roots=[bundle,Path(os.environ['WORK_DIR']),Path(os.environ['ISAAC_A0509_ROOT'])/'app']; seen=set(); rows=[]
skip={'assets','data','datasets','models','checkpoints','weights','reports','tools','build','dist','.git','.venv','venv','__pycache__','node_modules','site-packages','raw','logs','outputs','runs','third_party','vendor'}
key=re.compile(r'get_current_frame|get_rgba|get_rgb|primary.camera|secondary.camera|left.camera|right.camera|predict_action|action_chunk|action_horizon|unnorm_key|AutoProcessor|AutoModelForVision2Seq|OpenVLA|center_crop|crop_resize|image_processor|BGR2RGB|RGB2BGR|proprio|normalize|control_frequency|camera_frequency|inference_frequency|resize\(',re.I)
secret=re.compile(r'password|passwd|api[_-]?key|access[_-]?token|secret|credential|authorization|private[_-]?key|HF_TOKEN',re.I)
for rt in roots:
 if not rt.is_dir(): continue
 for directory,dirs,files in os.walk(rt):
  dirs[:]=[d for d in sorted(dirs) if d.lower() not in skip and not d.startswith('.') and not d.startswith('sim_to_sim_') and d!='sim-to-sim']
  for f in sorted(files):
   p=Path(directory)/f
   if p.suffix.lower() not in ('.py','.sh','.yaml','.yml','.toml','.json') or p in seen: continue
   seen.add(p)
   if p.is_symlink() or p.stat().st_size>2_000_000: continue
   try: raw=p.read_bytes(); txt=raw.decode('utf-8')
   except (OSError,UnicodeError): continue
   hits=[dict(line=i,text=l.strip()[:300]) for i,l in enumerate(txt.splitlines(),1) if key.search(l) and not secret.search(l)]
   if hits: rows.append(dict(path=str(p),sha256=hashlib.sha256(raw).hexdigest(),matches=hits[:80],match_count=len(hits)))
rows.sort(key=lambda x:(-sum(bool(re.search(r'predict_action|AutoProcessor|OpenVLA|action_chunk|unnorm_key',y['text'],re.I)) for y in x['matches']),-x['match_count'],x['path']))
(out/'vla_inventory.json').write_text(json.dumps(dict(status='BLOCKED',source_files_with_matches=len(rows),searched_roots=[str(r) for r in roots],candidates=rows[:100],actual_entrypoint_verified=False,preprocessor_tensor_identity_verified=False,model_weights_identity_verified=False,notes=['Static source inventory only; does not establish which path is active.','No model, external service, VLA inference or robot command is executed.']),indent=2))
