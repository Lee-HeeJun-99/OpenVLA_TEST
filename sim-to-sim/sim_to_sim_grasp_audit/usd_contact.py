import os,json
from pxr import Usd,UsdPhysics,UsdShade
from pathlib import Path
stage=Usd.Stage.Open(str(Path(os.environ["ISAAC_A0509_ROOT"])/"assets/a0509_urdf/USD/version_1/a0509_version_1_scaled_85x60.usda"))
rows=[]
for p in stage.Traverse():
 if p.HasAPI(UsdPhysics.CollisionAPI) or p.HasAPI(UsdPhysics.MaterialAPI) or p.IsA(UsdPhysics.Scene):
  attrs={}
  for a in p.GetAttributes():
   n=a.GetName()
   if any(s in n.lower() for s in ("physics","physx","friction","restitution","approximation","collision")):
    v=a.Get();attrs[n]={"value":str(v),"authored":a.HasAuthoredValueOpinion()}
  try:
   mat,_=UsdShade.MaterialBindingAPI(p).ComputeBoundMaterial("physics")
   bound=str(mat.GetPath()) if mat else None
  except Exception as e: bound={"error":str(e)}
  rows.append({"path":str(p.GetPath()),"schemas":p.GetAppliedSchemas(),"physics_material":bound,"attributes":attrs})
Path(os.environ["RESPONSE_DIR"],"usd_contact.json").write_text(json.dumps(rows,indent=2))
