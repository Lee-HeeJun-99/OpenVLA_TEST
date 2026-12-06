import os as _os, json as _json
from pathlib import Path as _Path
import omni.physics.tensors as _tensors
from pxr import UsdPhysics as _UP, UsdShade as _US
import traceback as _tb
_view = _tensors.create_simulation_view('numpy')
_view.set_subspace_roots('/')
_result = {'views':{}, 'stage':[], 'notes':'Raw runtime tensor material properties; no values changed.'}
for _path in ['/World/a0509/base','/World/a0509/link_6','/World/a0509/tool1_1','/World/a0509/tool1_2','/World/Cube_7cm','/World/Environment/Objects/YellowCube','/World/Environment/Objects/BlueCube','/World/Environment/Table/Top']:
    _row={}; _result['views'][_path]=_row
    try:
        _v=_view.create_rigid_body_view(_path)
        _row['count']=int(_v.count)
        _row['max_shapes']=int(_v.max_shapes)
        if _v.count < 1: raise RuntimeError('No rigid body found')
        for _method in ['get_material_properties','get_contact_offsets','get_rest_offsets','get_masses','get_inertias','get_coms']:
            try: _row[_method]=np.asarray(getattr(_v,_method)()).tolist()
            except Exception as _e: _row[_method+'_error']=repr(_e)
    except Exception as _e: _row['error']=repr(_e)
for _p in stage.Traverse():
    if not (_p.IsA(_UP.Scene) or _p.HasAPI(_UP.CollisionAPI) or _p.HasAPI(_UP.MaterialAPI) or _p.HasAPI(_UP.ArticulationRootAPI)):
        continue
    _attrs={}
    for _a in _p.GetAttributes():
        if any(_s in _a.GetName().lower() for _s in ('physx','physics','friction','restitution')):
            _attrs[_a.GetName()]={'value':str(_a.Get()),'authored':_a.HasAuthoredValueOpinion()}
    _result['stage'].append({'path':str(_p.GetPath()),'schemas':list(_p.GetAppliedSchemas()),'attributes':_attrs})
_Path(_os.environ['RESPONSE_DIR'],'runtime_contact.json').write_text(_json.dumps(_result,indent=2,allow_nan=False))
