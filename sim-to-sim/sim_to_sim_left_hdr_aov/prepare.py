import os,sys,json,tarfile,hashlib
from pathlib import Path
out=Path(os.environ['OUT']); ref=Path(os.environ['REF'])
with tarfile.open(sys.argv[1],'r:gz') as t:
    def read(name): return t.extractfile('./'+name).read()
    m=json.loads(read('fresh_capture.json')); assert len(m)==9
    rows=[]
    for x in m:
        name=x['task']+'_'+x['phase']; assert name in ('red_pregrasp','red_approach','red_close','red_lift','yellow_pregrasp','yellow_approach','yellow_lift','blue_pregrasp','blue_approach') and x['physics_ticks']==0
        v=x['views']['left_Camera']; rows.append(dict(task=x['task'],phase=x['phase'],state=x['state'],archived_stable=x['archived_stable']))
        for f in [v['image'],f'fresh/{name}/state.xml',f'fresh/{name}/left_Camera_mj.png']:
            dest=ref/f; dest.parent.mkdir(parents=True,exist_ok=True); dest.write_bytes(read(f))
    assert len({(x['task'],x['phase']) for x in rows})==9
    (out/'requested.json').write_text(json.dumps(rows,indent=2)); (ref/'manifest.json').write_text(json.dumps([dict(task=x['task'],phase=x['phase'],state=x['state'],view=x['views']['left_Camera']) for x in m],indent=2)); (ref/'thresholds.json').write_bytes(read('previous_prephysics_summary.json'))
