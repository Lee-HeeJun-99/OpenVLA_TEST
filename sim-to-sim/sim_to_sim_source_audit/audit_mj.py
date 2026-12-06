import os,json,hashlib,xml.etree.ElementTree as E
from pathlib import Path
import mujoco as mj
out=Path(os.environ['RESPONSE_DIR']); src=Path(os.environ['CANDIDATE']); root=E.parse(src).getroot(); m=mj.MjModel.from_xml_path(str(src))
def attrs(prefix):
    result={}
    for k in dir(m):
        if k.startswith(prefix):
            v=getattr(m,k)
            if hasattr(v,'tolist'): result[k]=v.tolist()
    return result
r={'source':str(src),'version':mj.__version__,'xml_sha256':hashlib.sha256(src.read_bytes()).hexdigest(),'assets':[], 'compiled':{},'names':{}}
for tag in ('mesh','texture','material'):
    for x in root.findall('asset/'+tag):
        a=dict(x.attrib); f=a.get('file')
        if f:
            p=src.parent/f; a['resolved_path']=str(p.resolve()); a['sha256']=hashlib.sha256(p.read_bytes()).hexdigest() if p.is_file() else None
        r['assets'].append({'type':tag,**a})
for pre in ('geom_rgba','geom_matid','mat_','light_','cam_'):
    r['compiled'].update(attrs(pre))
for tag,kind,n in [('geom',mj.mjtObj.mjOBJ_GEOM,m.ngeom),('material',mj.mjtObj.mjOBJ_MATERIAL,m.nmat),('light',mj.mjtObj.mjOBJ_LIGHT,m.nlight),('camera',mj.mjtObj.mjOBJ_CAMERA,m.ncam)]:
    r['names'][tag]=[mj.mj_id2name(m,kind,i) for i in range(n)]
for tag in ('visual','default','worldbody'):
    x=root.find(tag); r[tag]=E.tostring(x,encoding='unicode') if x is not None else None
(out/'mujoco_render_inputs.json').write_text(json.dumps(r,indent=2)); (out/'source_scene.xml').write_bytes(src.read_bytes())
