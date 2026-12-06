import os as _os,json as _json
from pathlib import Path as _Path
from pxr import UsdLux as _Lux, UsdGeom as _Geom, Sdf as _Sdf
import carb as _carb

def _val(v):
    if v is None or isinstance(v,(str,int,float,bool)): return v
    if isinstance(v,_Sdf.AssetPath): return {'path':v.path,'resolved':v.resolvedPath}
    try: return [_val(x) for x in v]
    except TypeError: return str(v)
_r={'lights':[], 'cameras':[], 'settings':{}}
for _p in stage.Traverse():
    if not (_p.HasAPI(_Lux.LightAPI) or _p.IsA(_Geom.Camera)): continue
    _row={'path':str(_p.GetPath()),'type':str(_p.GetTypeName()),'schemas':list(_p.GetAppliedSchemas()),'attrs':{}}
    for _a in _p.GetAttributes():
        try: _row['attrs'][_a.GetName()]={'value':_val(_a.Get()),'authored':_a.HasAuthoredValueOpinion()}
        except Exception as _e: _row['attrs'][_a.GetName()]={'error':str(_e)}
    _r['lights' if _p.HasAPI(_Lux.LightAPI) else 'cameras'].append(_row)
_s=_carb.settings.get_settings()
for _k in ['/rtx/lighting/defaultUsdLuxVersion','/rtx/post/tonemap/op','/rtx/post/tonemap/exposure','/rtx/post/tonemap/filmIso','/rtx/post/tonemap/cameraShutter','/rtx/post/tonemap/fNumber','/rtx/post/histogram/enabled','/rtx/post/autoExposure/enabled','/rtx/rendermode','/rtx/post/tonemap']:
    try: _r['settings'][_k]=_val(_s.get(_k))
    except Exception as _e: _r['settings'][_k]={'error':str(_e)}
_Path(_os.environ['OUT'],'isaac_lighting.json').write_text(_json.dumps(_r,indent=2))
