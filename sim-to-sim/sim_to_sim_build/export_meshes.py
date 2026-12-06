import json, os, sys
from pathlib import Path
from isaacsim import SimulationApp
app=SimulationApp({'headless':True})
try:
 from pxr import Usd, UsdGeom
 import numpy as np
 stage=Usd.Stage.Open(os.environ['ISAAC_A0509_ROOT']+'/assets/a0509_urdf/USD/version_1/a0509_version_1_scaled_85x60.usda')
 if not stage: raise RuntimeError('USD open failed')
 cache=UsdGeom.XformCache(Usd.TimeCode.Default())
 out=Path(sys.argv[1]); out.mkdir(parents=True,exist_ok=True)
 ref=json.load(open(Path(__file__).with_name('reference.json')))
 entries=[]
 for item in ref['prims']:
  path=item['path']; parts=path.split('/')
  if item['type']!='Mesh' or not path.startswith('/World/a0509/') or len(parts)<6: continue
  owner='/'.join(parts[:4]); mode=parts[4]
  if mode not in ('visuals','collisions'): continue
  prim=stage.GetPrimAtPath(path); mesh=UsdGeom.Mesh(prim)
  points=np.asarray(mesh.GetPointsAttr().Get(),dtype=float)
  counts=mesh.GetFaceVertexCountsAttr().Get(); indices=mesh.GetFaceVertexIndicesAttr().Get()
  if not len(points) or not len(counts): raise RuntimeError(path+' empty mesh')
  local=np.asarray(cache.GetLocalToWorldTransform(prim)) @ np.linalg.inv(np.asarray(cache.GetLocalToWorldTransform(stage.GetPrimAtPath(owner))))
  points=(np.c_[points,np.ones(len(points))]@local)[:,:3]
  flip=(mesh.GetOrientationAttr().Get()=='leftHanded') != (np.linalg.det(local[:3,:3])<0)
  name=f'mesh_{len(entries):03d}'; file=out/(name+'.obj')
  with file.open('w') as f:
   for v in points: f.write('v %.10g %.10g %.10g\n'%tuple(v))
   offset=0
   for n in counts:
    face=list(indices[offset:offset+n]); offset+=n
    for j in range(1,n-1):
     tri=[face[0]+1,face[j]+1,face[j+1]+1]
     if flip: tri.reverse()
     f.write('f %d %d %d\n'%tuple(tri))
  colors=mesh.GetDisplayColorAttr().Get(); color=list(colors[0]) if colors is not None and len(colors) else None
  entries.append(dict(name=name,path=path,owner=owner,mode=mode,file=str(file),color=color,nontri_faces=sum(int(n!=3) for n in counts)))
 if not entries: raise RuntimeError('No meshes exported')
 (out/'manifest.json').write_text(json.dumps(entries,indent=2))
 print('EXPORTED',len(entries))
finally:
 app.close()
