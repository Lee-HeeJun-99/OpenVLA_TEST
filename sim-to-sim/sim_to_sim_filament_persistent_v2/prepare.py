import os, json, hashlib, xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
import mujoco as mj
out=Path(os.environ['OUT']); src=Path(os.environ['SOURCE']); ref=Path(os.environ['PREVIOUS']);
root=ET.parse(src).getroot(); m=mj.MjModel.from_xml_path(str(src)); names=['Top','floor']; changed=[]
for name in names:
 gs=[g for g in root.findall('.//worldbody//geom') if g.get('name')==name]; assert len(gs)==1,name
 i=mj.mj_name2id(m,mj.mjtObj.mjOBJ_GEOM,name); assert i>=0 and (m.geom_contype[i] or m.geom_conaffinity[i]),name
 f=m.geom_friction[i].copy(); old=f.copy(); f[0]=.5; gs[0].set('friction',' '.join(format(float(x),'.17g') for x in f)); changed.append(dict(name=name,before=old.tolist(),after=f.tolist()))
xml=out/'environment_candidate.xml'; ET.ElementTree(root).write(xml,encoding='utf-8'); n=mj.MjModel.from_xml_path(str(xml))
expected=m.geom_friction.copy()
for name in names:expected[mj.mj_name2id(m,mj.mjtObj.mjOBJ_GEOM,name),0]=.5
assert np.array_equal(n.geom_friction,expected)
fields=['body_mass','body_inertia','body_ipos','body_iquat','body_pos','body_quat','geom_pos','geom_quat','geom_size','geom_contype','geom_conaffinity','geom_solref','geom_solimp','jnt_axis','jnt_range','actuator_gainprm','actuator_biasprm','actuator_ctrlrange','actuator_forcerange','actuator_trnid','dof_damping','cam_pos','cam_quat','cam_intrinsic','mat_rgba','mat_roughness','mat_metallic','light_pos','light_dir','light_intensity']
for f in fields: assert np.array_equal(getattr(m,f),getattr(n,f)),f
assert m.opt.timestep==n.opt.timestep
# Reproduce prior moving marker benchmark, not new control trajectories.
cfg=json.loads((ref/'config.json').read_text()); rows=json.loads((ref/'frames.json').read_text()); assert len(rows)==100
assert m.na==0 and m.nmocap==0, 'Previous snapshot records lack act/mocap; cannot reconstruct safely'
assert all(len(r['qpos'])==m.nq and len(r['qvel'])==m.nv and len(r['ctrl'])==m.nu for r in rows)
asset=root.find('asset'); ET.SubElement(asset,'material',name='sensor_marker_mat',rgba='1 0 1 1',emission='1',roughness='1',metallic='0'); ET.SubElement(root.find('worldbody'),'geom',name='sensor_marker',type='sphere',size='.015',pos=' '.join(format(float(x),'.17g') for x in cfg['marker_world']),material='sensor_marker_mat',contype='0',conaffinity='0',group='2')
ET.ElementTree(root).write(out/'benchmark.xml',encoding='utf-8'); bm=mj.MjModel.from_xml_path(str(out/'benchmark.xml')); assert bm.nq==m.nq and bm.nv==m.nv and bm.nu==m.nu and bm.na==m.na and bm.nmocap==m.nmocap
(out/'environment_report.json').write_text(json.dumps(dict(source=str(src),source_sha256=hashlib.sha256(src.read_bytes()).hexdigest(),candidate_sha256=hashlib.sha256(xml.read_bytes()).hexdigest(),friction_changes=changed,unchanged_fields=fields,physics_steps=0,notes=['Only sliding friction for Top and floor changed; torsion and rolling preserved.','No friction change to table legs.','Candidate retains original XML timestep; benchmark replays previously collected 600Hz states.','No approval of cross-engine renderer equivalence.']),indent=2))
