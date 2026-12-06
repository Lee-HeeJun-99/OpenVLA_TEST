import os,json,sys
from pathlib import Path
from isaacsim import SimulationApp
root=Path(os.environ['ISAAC_SIM_ROOT']); kit=root/'apps/isaacsim.exp.base.zero_delay.kit'
app=SimulationApp({'headless':True,'renderer':'RaytracedLighting'},experience=str(kit))
try:
 import carb, omni.usd, numpy as np
 from pxr import UsdGeom,UsdLux,UsdShade,Gf,Sdf,Usd
 from isaacsim.sensors.camera import Camera
 from PIL import Image
 from common import *
 out=Path(os.environ['OUT']); settings=carb.settings.get_settings()
 # Read-only audit of authored and composed source lights, if accessible.
 source=Path(os.environ['ISAAC_A0509_ROOT'])/'assets/a0509_urdf/USD/version_1/a0509_version_1_scaled_85x60.usda'
 audit={'path':str(source),'exists':source.exists()}
 if source.exists():
  try:
   ss=Usd.Stage.Open(str(source)); audit['lights']=[{'path':str(pr.GetPath()),'type':pr.GetTypeName(),'schemas':list(pr.GetAppliedSchemas()),'attributes':{a.GetName():{'value':str(a.Get()),'authored':a.HasAuthoredValueOpinion()} for a in pr.GetAttributes()}} for pr in ss.Traverse() if pr.IsA(UsdLux.DistantLight) or pr.IsA(UsdLux.DomeLight)]
  except Exception as e: audit['error']=repr(e)
 (out/'source_usd_lights.json').write_text(json.dumps(audit,indent=2))
 ctx=omni.usd.get_context(); ctx.new_stage(); stage=ctx.get_stage(); UsdGeom.SetStageUpAxis(stage,UsdGeom.Tokens.z); UsdGeom.SetStageMetersPerUnit(stage,1)
 for k,v in {'/rtx/post/tonemap/op':6,'/rtx/post/tonemap/filmIso':100.,'/rtx/post/tonemap/cameraShutter':50.,'/rtx/post/tonemap/fNumber':5.,'/rtx/post/histogram/enabled':False}.items(): settings.set(k,v)
 UsdGeom.Xform.Define(stage,'/World'); stage.SetDefaultPrim(stage.GetPrimAtPath('/World'))
 camera=UsdGeom.Camera.Define(stage,'/World/Camera'); camera.AddTranslateOp().Set(Gf.Vec3d(0,0,Z)); camera.CreateFocalLengthAttr(FOCAL*36/WIDTH); camera.CreateHorizontalApertureAttr(36.); camera.CreateVerticalApertureAttr(36*HEIGHT/WIDTH); camera.CreateClippingRangeAttr(Gf.Vec2f(.05,100))
 mats=[]
 for i,(x,v) in enumerate(zip(XS,LEVELS)):
  mesh=UsdGeom.Mesh.Define(stage,f'/World/Panel{i}'); mesh.CreatePointsAttr([Gf.Vec3f(x+a,b,0) for a,b in [(-.16,-.3),(.16,-.3),(.16,.3),(-.16,.3)]]); mesh.CreateFaceVertexCountsAttr([4]); mesh.CreateFaceVertexIndicesAttr([0,1,2,3]); mesh.CreateSubdivisionSchemeAttr('none'); mesh.CreateDoubleSidedAttr(True)
  mat=UsdShade.Material.Define(stage,f'/World/Material{i}'); shader=UsdShade.Shader.Define(stage,f'/World/Material{i}/Shader'); shader.CreateIdAttr('UsdPreviewSurface'); shader.CreateInput('diffuseColor',Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(v)); shader.CreateInput('roughness',Sdf.ValueTypeNames.Float).Set(.5); shader.CreateInput('metallic',Sdf.ValueTypeNames.Float).Set(0.); shader.CreateInput('emissiveColor',Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(0)); mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(),'surface'); UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(mat); mats.append(shader)
 key=UsdLux.DistantLight.Define(stage,'/World/Key'); key.CreateAngleAttr(2.); key.CreateNormalizeAttr(False); key.AddRotateXYZOp().Set(Gf.Vec3f(0)); dome=UsdLux.DomeLight.Define(stage,'/World/Dome'); dome.CreateNormalizeAttr(False)
 cam=Camera(prim_path='/World/Camera',resolution=(WIDTH,HEIGHT)); cam.initialize(); import omni.timeline; omni.timeline.get_timeline_interface().play()
 import omni.replicator.core as rep
 import traceback
 rp=getattr(cam,'_render_product_path',None)
 if not rp:
  rp=cam.get_render_product_path()
 names=['HdrColor','LdrColor','DiffuseAlbedo','SpecularAlbedo','DirectDiffuse','DirectSpecular','IndirectDiffuse','Reflections','EmissionAndForegroundMask','Roughness']
 ann={}; errors={}
 for name in names:
  try:
   a=rep.AnnotatorRegistry.get_annotator(name); a.attach([rp]); ann[name]=a
  except Exception: errors[name]=traceback.format_exc()
 (out/'attach.json').write_text(json.dumps({'render_product':str(rp),'attached':list(ann),'errors':errors},indent=2))
 records={}; evidence={}
 for case in [c for c in CASES if c["name"]==os.environ["STANDARD_CASE"]]:
  # RTX shutter setting and exposureTime are both recorded; exposureTime is the UI control.
  ev=case['ev']; settings.set('/rtx/post/tonemap/op',1 if case['tone']=='linear' else 6)
  settings.set('/rtx/post/tonemap/filmIso',100.)
  settings.set('/rtx/post/tonemap/fNumber',5.)
  settings.set('/rtx/post/tonemap/cameraShutter',50./(2.**ev))
  settings.set('/rtx/post/tonemap/exposureTime',.02*(2.**ev))
  settings.set('/rtx/post/tonemap/enableSrgbToGamma',case.get('gamma',True))
  tint=case.get('tint',False); key.CreateIntensityAttr().Set(float(case['key'])); key.CreateColorAttr().Set(Gf.Vec3f(*(KEY_COLOR if tint else (1,1,1)))); dome.CreateIntensityAttr().Set(float(case['dome'])); dome.CreateColorAttr().Set(Gf.Vec3f(*(DOME_COLOR if tint else (1,1,1))))
  # Normal-incidence white tests; source-tint case also uses normal incidence, not task light angle.
  key.GetPrim().GetAttribute('xformOp:rotateXYZ').Set(Gf.Vec3f(0,case['angle'],0))
  for s,v in zip(mats,LEVELS):
   s.GetInput('roughness').Set(case['rough'])
   s.GetInput('diffuseColor').Set(Gf.Vec3f(0 if case.get('emission') else v)); s.GetInput('emissiveColor').Set(Gf.Vec3f(v if case.get('emission') else 0))
  # Preserve a time series rather than only one post-warmup frame.
  trace=[]
  # All five panel means, consecutive checkpoints; no resampling.
  stable=0
  for j in range(1600):
   app.update()
   if (j+1)%40==0:
    raw=ann['HdrColor'].get_data(); raw=raw['data'] if isinstance(raw,dict) else raw
    ar=np.asarray(raw)
    vals=[]
    for x in XS:
     u=round(WIDTH/2+FOCAL*x/Z); v=HEIGHT//2
     vals.append(float(np.mean(ar[v-12:v+13,u-12:u+13,:3],dtype=np.float64)))
    delta=max(abs(a-b)/max(abs(a),abs(b),1e-4) for a,b in zip(vals,trace[-1]['panels'])) if trace else None
    stable=stable+1 if delta is not None and delta<=.005 else 0
    trace.append({'update':j+1,'panels':vals,'max_relative_change':delta,'stable_intervals':stable})
    if j+1>=320 and stable>=5: break
  (out/(case['name']+'_convergence.json')).write_text(json.dumps(trace,indent=2))
  stage.Export(str(out/('isaac_'+case['name']+'.usda')))
  a=np.asarray(cam.get_rgba()); assert a.shape[:2]==(HEIGHT,WIDTH),a.shape
  records[case['name']]={'rgba_dtype':str(a.dtype),'rgba_min':float(a.min()),'rgba_max':float(a.max()),'settings':{k:settings.get('/rtx/post/tonemap/'+k) for k in ('op','filmIso','cameraShutter','fNumber','exposureTime','enableSrgbToGamma','cm2Factor','colorMode')}}
  (out/'isaac_effective.json').write_text(json.dumps(records,indent=2,default=str))
  np.save(out/('isaac_'+case['name']+'_rgba.npy'),a)
  if np.issubdtype(a.dtype,np.floating): a=np.clip(a*(255 if a.max()<=1 else 1),0,255)
  Image.fromarray(a[:,:,:3].astype(np.uint8)).save(out/('isaac_'+case['name']+'.png'))
  evidence[case['name']]={}
  for name,annotator in ann.items():
   try:
    raw=annotator.get_data()
    if isinstance(raw,dict): raw=raw['data']
    arr=np.asarray(raw)
    if arr.ndim==2: arr=arr[:,:,None]
    if arr.ndim!=3 or min(arr.shape[:2])<1: raise ValueError(f'unexpected shape {arr.shape}')
    ah,aw=arr.shape[:2]; rx=max(1,round(12*aw/WIDTH)); ry=max(1,round(12*ah/HEIGHT))
    def panel_roi(x):
     u=round((WIDTH/2+FOCAL*x/Z)*aw/WIDTH); v=ah//2
     return arr[v-ry:v+ry+1,u-rx:u+rx+1]
    if not np.issubdtype(arr.dtype,np.number): raise ValueError(str(arr.dtype))
    finite=np.isfinite(arr)
    row={'dtype':str(arr.dtype),'shape':list(arr.shape),'finite_fraction':float(finite.mean()),'finite_by_channel':finite.mean(axis=(0,1)).tolist(),'min':float(arr[finite].min()) if finite.any() else None,'max':float(arr[finite].max()) if finite.any() else None,'panels':[]}
    for x in XS:
     roi=panel_roi(x).astype(np.float64)
     row['panels'].append({'mean':np.mean(roi,axis=(0,1)).tolist(),'std':np.std(roi,axis=(0,1)).tolist()})
    # Keep full HDR and LDR arrays; other AOVs preserve exact central ROIs to limit disk.
    if name in ('HdrColor','LdrColor'): np.savez_compressed(out/f'{case["name"]}_{name}.npz',data=arr)
    else: np.savez_compressed(out/f'{case["name"]}_{name}.npz',data=arr)
    evidence[case['name']][name]=row
   except Exception: evidence[case['name']][name]={'error':traceback.format_exc()}
  (out/'aov_metrics.json').write_text(json.dumps(evidence,indent=2))
  print(case['name'],flush=True)
 keys=['op','filmIso','cameraShutter','fNumber','enableSrgbToGamma','colorMode','dither','exposureTime','cm2Factor','irayReinhard/crushBlacks','irayReinhard/burnHighlights','irayReinhard/saturation']; (out/'isaac_settings.json').write_text(json.dumps({k:settings.get('/rtx/post/tonemap/'+k) for k in keys},default=str,indent=2))
 try:
  import omni.replicator.core as rep
  registry=rep.AnnotatorRegistry
  names=getattr(registry,'get_registered_annotators',None)
  result=names() if callable(names) else None
  (out/'isaac_annotator_registry.txt').write_text(repr(result)+'\n'+repr([n for n in dir(registry) if not n.startswith('_')]))
 except Exception as e: (out/'isaac_annotator_registry.txt').write_text(repr(e))
finally: app.close()
