#!/usr/bin/env bash
set -Eeuo pipefail
ROOT="${S2S_ROOT:-$HOME/a0509_vla_linux_field_bundle_20260903/lhj/sim-to-sim}"
PREV="$ROOT/reports/alignment/prephysics_followup_20261206_141231_132248"
MODEL="${1:-$PREV/tint.xml}"
PY="${S2S_PYTHON:-python3}"
OUT="$ROOT/reports/alignment/hold_diagnostic_$(date +%Y%m%d_%H%M%S)_$$"
mkdir -p "$OUT"
finish(){ rc=$?; trap - EXIT; printf '%s\n' "$rc" > "$OUT/exit_code.txt"; tar -czf "$OUT.tar.gz" -C "$OUT" .; printf '\nRESULT: %s.tar.gz\n' "$OUT"; exit "$rc"; }
trap finish EXIT
exec > >(tee "$OUT/run.log") 2>&1
[[ -f "$MODEL" ]] || { echo "Model missing: $MODEL"; exit 2; }
sha256sum "$MODEL" > "$OUT/model.sha256"
cp "$MODEL" "$OUT/tint.xml"
"$PY" - "$MODEL" "$OUT" <<'PY'
import sys, json, math, pathlib, hashlib
import numpy as np
import mujoco as mj
model, out = sys.argv[1], pathlib.Path(sys.argv[2])
assert mj.__version__ == '3.15.0', f'Expected MuJoCo 3.15.0, got {mj.__version__}'
print('MuJoCo',mj.__version__)
def dump(name,obj):
    (out/name).write_text(json.dumps(obj, indent=2, allow_nan=False))
def name(m,t,i): return mj.mj_id2name(m,t,int(i)) or f'#{i}'
def arr(x): return np.asarray(x).tolist()
J=mj.mjtObj.mjOBJ_JOINT; A=mj.mjtObj.mjOBJ_ACTUATOR; G=mj.mjtObj.mjOBJ_GEOM; C=mj.mjtObj.mjOBJ_CAMERA
base=mj.MjModel.from_xml_path(model)
assert abs(base.opt.timestep-1/60)<1e-10
names=[f'joint_{i}' for i in range(1,7)]+['gripper_joint_1','gripper_joint_2']
ids=[mj.mj_name2id(base,J,n) for n in names]; assert min(ids)>=0
qa=base.jnt_qposadr[ids]; da=base.jnt_dofadr[ids]
cam=mj.mj_name2id(base,C,'left_Camera'); assert cam>=0
key=mj.mj_name2id(base,mj.mjtObj.mjOBJ_KEY,'home'); assert key>=0
meta={'version':mj.__version__,'model':model,'timestep':base.opt.timestep,'gravity':arr(base.opt.gravity),'disableflags':int(base.opt.disableflags),'qpos_indices':arr(qa),'dof_indices':arr(da),'joint_names':names,'home_qpos':arr(base.key_qpos[key]),'home_ctrl':arr(base.key_ctrl[key]),'actuators':[]}
for i in range(base.nu):
    meta['actuators'].append({'name':name(base,A,i),'trnid':arr(base.actuator_trnid[i]),'gainprm':arr(base.actuator_gainprm[i]),'biasprm':arr(base.actuator_biasprm[i]),'gear':arr(base.actuator_gear[i]),'ctrlrange':arr(base.actuator_ctrlrange[i]),'forcerange':arr(base.actuator_forcerange[i]),'trntype':int(base.actuator_trntype[i]),'gaintype':int(base.actuator_gaintype[i]),'biastype':int(base.actuator_biastype[i])})
dump('config.json',meta)
fields=['qpos','qvel','qacc','ctrl','actuator_force','qfrc_actuator','qfrc_bias','qfrc_passive','qfrc_constraint','qfrc_applied','actuator_length','actuator_velocity']
flag=mj.mjtDisableBit
summ={}; baseline=None
for case in ['baseline','baseline_repeat','gravity_off','contact_off','actuation_off']:
    m=mj.MjModel.from_xml_path(model)
    if case=='gravity_off': m.opt.gravity[:]=0
    if case=='contact_off': m.opt.disableflags |= int(flag.mjDSBL_CONTACT)
    if case=='actuation_off': m.opt.disableflags |= int(flag.mjDSBL_ACTUATION)
    d=mj.MjData(m); mj.mj_resetDataKeyframe(m,d,key); d.ctrl[:]=m.key_ctrl[key]; mj.mj_forward(m,d)
    initial=d.qpos.copy(); initial_cam=d.cam_xpos[cam].copy(); target=d.ctrl.copy(); states=[]; first={}; maxerr=np.zeros(8); maxcam=0.; warnings=0
    with (out/f'{case}.jsonl').open('w') as f:
        for tick in range(3601):
            if tick:
                d.ctrl[:]=target; mj.mj_step(m,d); mj.mj_forward(m,d)
            error=np.abs(d.qpos[qa]-initial[qa]); error[:6]*=180/math.pi; error[6:]*=1000
            ce=float(np.linalg.norm(d.cam_xpos[cam]-initial_cam)*1000)
            maxerr=np.maximum(maxerr,error); maxcam=max(maxcam,ce)
            for i,n in enumerate(names):
                if error[i]>(0.1 if i<6 else 0.5) and n not in first: first[n]={'tick':tick,'time':float(d.time),'error':float(error[i])}
            if ce>2 and 'camera' not in first: first['camera']={'tick':tick,'time':float(d.time),'error_mm':ce}
            contacts=[]
            for j in range(d.ncon):
                c=d.contact[j]; force=np.zeros(6); mj.mj_contactForce(m,d,j,force)
                contacts.append({'geom1':name(m,G,c.geom1),'geom2':name(m,G,c.geom2),'dist':float(c.dist),'force_contact_frame':arr(force)})
            w=[int(x.number) for x in d.warning]; warnings=max(warnings,sum(w))
            rec={'tick':tick,'time':float(d.time),'camera_pos':arr(d.cam_xpos[cam]),'camera_rot':arr(d.cam_xmat[cam]),'contacts':contacts,'warnings':w,'error_deg_or_mm':arr(error),'camera_displacement_mm':ce}
            rec.update({k:arr(getattr(d,k)) for k in fields}); f.write(json.dumps(rec,allow_nan=False,separators=(',',':'))+'\n')
            states.append(np.concatenate([d.qpos,d.qvel,d.ctrl]))
    s={'max_joint_error_deg_or_mm':dict(zip(names,arr(maxerr))),'max_camera_displacement_from_initial_mm':maxcam,'first_threshold_crossing':first,'warnings':warnings,'diagnostic_thresholds':{'arm_deg':.1,'finger_mm':.5,'camera_mm':2},'hold_stability_pass':bool(not first and warnings==0),'gravity':arr(m.opt.gravity),'disableflags':int(m.opt.disableflags)}
    if case=='baseline': baseline=np.asarray(states)
    else: s['max_state_difference_vs_baseline']=float(np.max(np.abs(np.asarray(states)-baseline)))
    summ[case]=s; print(case,json.dumps(s,ensure_ascii=False),flush=True)
dump('summary.json',{'cases':summ,'scope':'Diagnostic only; ablations are not fixes; camera displacement from initial differs from historical range metric. No physics alignment approval. mj_forward after step is used for coherent force diagnostics and may differ from original loop.'})
PY
sha256sum -c "$OUT/model.sha256"
