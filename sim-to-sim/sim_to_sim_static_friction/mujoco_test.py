import os,json,xml.etree.ElementTree as ET
from pathlib import Path
import mujoco as mj
import numpy as np
from protocol import MASS,HALF,PLACES,trial
out=Path(os.environ['RESPONSE_DIR']);src=Path(os.environ['SOURCE']);results=[]
for variant in ('original','surface_0p5'):
 for name,loc in PLACES.items():
    root=ET.parse(src).getroot(); wb=root.find('worldbody');gname={'table':'Top','floor':'floor'}[name];target=next(g for g in wb.iter('geom') if g.get('name')==gname)
    if variant!='original':target.set('friction','.5 .005 .0001')
    body=ET.SubElement(wb,'body',name='friction_audit',pos=f'{loc[0]} {loc[1]} {loc[2]+HALF[2]+.003}');ET.SubElement(body,'freejoint',name='friction_audit_free');ET.SubElement(body,'geom',name='friction_audit_geom',type='box',size=' '.join(map(str,HALF)),mass=str(MASS),friction='.5 .005 .0001',contype='1',conaffinity='3')
    xml=out/f'{variant}_{name}.xml';ET.ElementTree(root).write(xml,encoding='utf-8');m=mj.MjModel.from_xml_path(str(xml));m.opt.timestep=1/600;d=mj.MjData(m)
    b=mj.mj_name2id(m,mj.mjtObj.mjOBJ_BODY,'friction_audit');j=mj.mj_name2id(m,mj.mjtObj.mjOBJ_JOINT,'friction_audit_free');a=m.jnt_qposadr[j];v=m.jnt_dofadr[j];tg=mj.mj_name2id(m,mj.mjtObj.mjOBJ_GEOM,gname);pg=mj.mj_name2id(m,mj.mjtObj.mjOBJ_GEOM,'friction_audit_geom');assert min(b,j,tg,pg)>=0
    contacts=set()
    def reset(velocity=0.,settled=False):
        if not settled:
            mj.mj_resetData(m,d);d.qpos[a:a+7]=[loc[0],loc[1],loc[2]+HALF[2]+.003,1,0,0,0];contacts.clear()
            # Keep original robot joint targets at initial qpos; no gain modification.
            for ai in range(m.nu):
                ji=m.actuator_trnid[ai,0]
                if ji>=0 and m.jnt_type[ji] in (mj.mjtJoint.mjJNT_HINGE,mj.mjtJoint.mjJNT_SLIDE):d.ctrl[ai]=d.qpos[m.jnt_qposadr[ji]]
        d.qvel[v:v+6]=[0,velocity,0,0,0,0];mj.mj_forward(m,d)
    def read():return d.qpos[a:a+3].copy(),d.qpos[a+3:a+7].copy(),d.qvel[v:v+3].copy(),d.qvel[v+3:v+6].copy()
    def step(f):
        d.xfrc_applied[b]=[0,f,0,0,0,0];mj.mj_step(m,d)
        for c in d.contact[:d.ncon]:
            if pg in (c.geom1,c.geom2):contacts.add(int(c.geom2 if c.geom1==pg else c.geom1))
    for mode in ('static','dynamic'):
        for r in range(3):
            res=trial(reset,read,step,1/600,mode,r);res.update(engine='mujoco',variant=variant,surface=name,surface_friction=m.geom_friction[tg].tolist(),contact_geom_ids=sorted(contacts),expected_contact_id=int(tg),warnings=sum(int(w.number) for w in d.warning));
            if contacts!={tg} or res['warnings']:res['mu']=None;res['note']='unexpected contact or physics warning'
            results.append(res);print(name,variant,mode,r,res['mu'],flush=True);(out/'mujoco.json').write_text(json.dumps(results,indent=2,allow_nan=False))
