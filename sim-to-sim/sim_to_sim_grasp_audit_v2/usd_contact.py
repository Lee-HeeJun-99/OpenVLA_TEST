import os, json
from pathlib import Path
from isaacsim import SimulationApp
app = SimulationApp({'headless': True})
try:
    from pxr import Usd, UsdPhysics, UsdShade
    scene = Path(os.environ['ISAAC_A0509_ROOT'])/'assets/a0509_urdf/USD/version_1/a0509_version_1_scaled_85x60.usda'
    stage = Usd.Stage.Open(str(scene))
    if not stage: raise RuntimeError('Cannot open USD stage')
    rows = []
    for p in Usd.PrimRange.Stage(stage, Usd.TraverseInstanceProxies()):
        schemas = list(p.GetAppliedSchemas())
        if not (p.HasAPI(UsdPhysics.CollisionAPI) or p.HasAPI(UsdPhysics.MaterialAPI) or p.IsA(UsdPhysics.Scene) or any('Material' in x or 'Collision' in x for x in schemas)):
            continue
        attrs = {}
        for a in p.GetAttributes():
            n = a.GetName()
            if any(s in n.lower() for s in ('physics','physx','friction','restitution','approximation','collision')):
                attrs[n] = {'value': str(a.Get()), 'authored': a.HasAuthoredValueOpinion()}
        bindings = {}
        for purpose in ('physics', ''):
            try:
                mat, rel = UsdShade.MaterialBindingAPI(p).ComputeBoundMaterial(purpose)
                bindings[purpose or 'allPurpose'] = {'path': str(mat.GetPath()) if mat else None, 'schemas': list(mat.GetPrim().GetAppliedSchemas()) if mat else [], 'relationship': str(rel.GetPath()) if rel else None}
            except Exception as e:
                bindings[purpose or 'allPurpose'] = {'error': str(e)}
        rows.append({'path': str(p.GetPath()), 'schemas': schemas, 'bindings': bindings, 'attributes': attrs})
    if not rows: raise RuntimeError('No physics prims extracted')
    Path(os.environ['RESPONSE_DIR'],'usd_contact.json').write_text(json.dumps({'scene':str(scene),'note':'Composed USD only; unauthored engine defaults and runtime overrides are not confirmed.','rows':rows},indent=2))
    print('USD contact rows:',len(rows),flush=True)
finally:
    app.close()
