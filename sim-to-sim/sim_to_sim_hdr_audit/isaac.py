import os,json,sys
from pathlib import Path
from isaacsim import SimulationApp
root=Path(os.environ['ISAAC_SIM_ROOT']); kit=root/'apps/isaacsim.exp.base.zero_delay.kit'
app=SimulationApp({'headless':True,'renderer':'RaytracedLighting'},experience=str(kit))
try:
 import carb, omni.usd, numpy as np
 from pxr import UsdGeom,UsdLux,UsdShade,Gf,Sdf
 from isaacsim.sensors.camera import Camera
 from PIL import Image
 from common import *
 out=Path(os.environ['OUT']); settings=carb.settings.get_settings()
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
 records={}
 for case in CASES:
  # RTX shutter setting and exposureTime are both recorded; exposureTime is the UI control.
  ev=case['ev']; settings.set('/rtx/post/tonemap/op',1 if case['tone']=='linear' else 6)
  settings.set('/rtx/post/tonemap/filmIso',100.)
  settings.set('/rtx/post/tonemap/fNumber',5.)
  settings.set('/rtx/post/tonemap/cameraShutter',50./(2.**ev))
  settings.set('/rtx/post/tonemap/exposureTime',.02*(2.**ev))
  settings.set('/rtx/post/tonemap/enableSrgbToGamma',case.get('gamma',True))
  tint=case.get('tint',False); key.CreateIntensityAttr().Set(float(case['key'])); key.CreateColorAttr().Set(Gf.Vec3f(*(KEY_COLOR if tint else (1,1,1)))); dome.CreateIntensityAttr().Set(float(case['dome'])); dome.CreateColorAttr().Set(Gf.Vec3f(*(DOME_COLOR if tint else (1,1,1))))
  # Normal-incidence white tests; source-tint case also uses normal incidence, not task light angle.
  for s,v in zip(mats,LEVELS):
   s.GetInput('diffuseColor').Set(Gf.Vec3f(0 if case.get('emission') else v)); s.GetInput('emissiveColor').Set(Gf.Vec3f(v if case.get('emission') else 0))
  for j in range(40): app.update()
  stage.Export(str(out/('isaac_'+case['name']+'.usda')))
  a=np.asarray(cam.get_rgba()); assert a.shape[:2]==(HEIGHT,WIDTH),a.shape
  records[case['name']]={'rgba_dtype':str(a.dtype),'rgba_min':float(a.min()),'rgba_max':float(a.max()),'settings':{k:settings.get('/rtx/post/tonemap/'+k) for k in ('op','filmIso','cameraShutter','fNumber','exposureTime','enableSrgbToGamma','cm2Factor','colorMode')}}
  (out/'isaac_effective.json').write_text(json.dumps(records,indent=2,default=str))
  np.save(out/('isaac_'+case['name']+'_rgba.npy'),a)
  if np.issubdtype(a.dtype,np.floating): a=np.clip(a*(255 if a.max()<=1 else 1),0,255)
  Image.fromarray(a[:,:,:3].astype(np.uint8)).save(out/('isaac_'+case['name']+'.png'))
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
