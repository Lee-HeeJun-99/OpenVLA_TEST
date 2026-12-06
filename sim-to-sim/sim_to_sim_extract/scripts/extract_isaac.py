import os, json, math, hashlib
from pathlib import Path
from isaacsim import SimulationApp
app = SimulationApp({'headless': True})
try:
    from pxr import Usd, UsdGeom
    root = Path(os.environ['ISAAC_A0509_ROOT'])
    scene = root/'assets/a0509_urdf/USD/version_1/a0509_version_1_scaled_85x60.usda'
    stage = Usd.Stage.Open(str(scene))
    if not stage: raise RuntimeError('Cannot open USD')
    cache = UsdGeom.XformCache(Usd.TimeCode.Default())
    def val(x):
        if x is None or isinstance(x,(str,bool,int)): return x
        if isinstance(x,float): return x if math.isfinite(x) else str(x)
        try: return [val(i) for i in x]
        except TypeError: return str(x)
    result = {'scene':str(scene),'meters_per_unit':UsdGeom.GetStageMetersPerUnit(stage),'up_axis':str(UsdGeom.GetStageUpAxis(stage)), 'layers':[str(x.realPath or x.identifier) for x in stage.GetUsedLayers()], 'prims':[]}
    for p in Usd.PrimRange.Stage(stage, Usd.TraverseInstanceProxies()):
        typ=p.GetTypeName(); attrs={}
        for a in p.GetAttributes():
            n=a.GetName()
            if n in ('points','faceVertexIndices','faceVertexCounts','normals','extent') or n.startswith('primvars:') and not n.startswith('primvars:display'): continue
            if a.HasAuthoredValueOpinion() or typ=='Camera' or n.startswith(('physics:','physx')):
                try: attrs[n]=val(a.Get())
                except Exception as e: attrs[n]={'error':str(e)}
        row={'path':str(p.GetPath()),'type':typ,'schemas':list(p.GetAppliedSchemas()),'attributes':attrs,'relationships':{r.GetName():[str(t) for t in r.GetTargets()] for r in p.GetRelationships() if r.HasAuthoredTargets()}}
        if p.IsA(UsdGeom.Xformable):
            row['world_matrix_row_vector']=val(cache.GetLocalToWorldTransform(p))
        if p.IsA(UsdGeom.Boundable):
            try:
                b=UsdGeom.BBoxCache(Usd.TimeCode.Default(),[UsdGeom.Tokens.default_,UsdGeom.Tokens.render,UsdGeom.Tokens.proxy]).ComputeWorldBound(p).ComputeAlignedBox()
                if not b.IsEmpty(): row['world_aabb']=[val(b.GetMin()),val(b.GetMax())]
            except Exception as e: row['bbox_error']=str(e)
        result['prims'].append(row)
    out=Path(os.environ['ALIGN_OUT'])/'isaac_usd.json'; out.write_text(json.dumps(result,indent=2,ensure_ascii=False,allow_nan=False)); print('USD extraction:',len(result['prims']),out,flush=True)
finally:
    app.close()
