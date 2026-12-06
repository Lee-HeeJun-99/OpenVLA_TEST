import json,sys,statistics
from pathlib import Path
root=Path(sys.argv[1]); report={}
for p in sorted(root.glob('case_*')):
    f=p/'samples.json'
    if not f.exists(): continue
    rows=[r for r in json.loads(f.read_text()) if not r['warmup']]; out={'samples':len(rows),'physics_counts':sorted(set(r['physics_steps'] for r in rows)),'cameras':{}}; events={}
    for name in ('primary','secondary'):
        valid=[r for r in rows if 'sha256' in r['camera'].get(name,{})]; d={}; events[name]={}
        for field in ('sha256','stamp','rendering_time'):
            ix=[b['index'] for a,b in zip(valid,valid[1:]) if a['camera'][name].get(field)!=b['camera'][name].get(field)]; times=[r['time_after'] for r in valid if r['index'] in ix]; delta=[b-a for a,b in zip(times,times[1:])]; med=statistics.median(delta) if delta else None
            d[field]={'changes':len(ix),'median_sim_interval_s':med,'median_sim_hz':1/med if med and med>0 else None,'indices':ix}; events[name][field]=set(ix)
        d['valid']=len(valid); out['cameras'][name]=d
    out['stereo_same_update']={k:len(events['primary'][k]&events['secondary'][k]) for k in events['primary']}; out['exact_exposure_sync_verified']=False; report[p.name]=out
(root/'summary.json').write_text(json.dumps(report,indent=2)); print(json.dumps(report,indent=2))
