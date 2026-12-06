import json,sys,statistics
from pathlib import Path
p=Path(sys.argv[1]); a=json.loads((p/'latency_rows.json').read_text())
result={}
for key in ['new_metadata','new_rgb']:
    ix=[i for i,r in enumerate(a) if i>=60 and r[key] and r['magenta'] is not None]
    scores=[]
    for lag in range(25):
        match=sum((a[i]['magenta']>.5)==(a[i-lag]['phase']==0) for i in ix)
        scores.append(dict(lag_ticks=lag,lag_ms=lag*1000/60,matches=match,count=len(ix),fraction=match/len(ix) if ix else None))
    result[key]=dict(count=len(ix),scores=sorted(scores,key=lambda x:x['fraction'] or 0,reverse=True),median_gap_ticks=statistics.median([j-i for i,j in zip(ix,ix[1:])]) if len(ix)>1 else None)
result['exact_exposure_verified']=False
(p/'latency_report.json').write_text(json.dumps(result,indent=2)); print(json.dumps(result,indent=2))
