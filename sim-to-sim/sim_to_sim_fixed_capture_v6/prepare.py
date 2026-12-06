import os,json
from pathlib import Path
r=Path(os.environ['REF']); o=Path(os.environ['OUT'])
a=json.loads((r/'paired_rgb.json').read_text())['rows']
rows=[dict(task=x['task'],phase=x['phase'],state=x['source_snapshot'],archived_stable=x['capture_quality']['stable_window_pass']) for x in a if x['capture_quality']['stable_window_pass'] or (x['task'],x['phase'])==('red','close')]
assert len(rows)==9 and any((x['task'],x['phase'])==('red','close') for x in rows)
(o/'requested.json').write_text(json.dumps(rows,indent=2))
