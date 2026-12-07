import sys,tarfile,json
from pathlib import Path
poses=('red_pregrasp','yellow_pregrasp','blue_pregrasp')
paired,conv,root=sys.argv[1:]; root=Path(root)

def extract(archive,group,names):
    dst=root/group; dst.mkdir(parents=True,exist_ok=True); remaining=set(names)
    with tarfile.open(archive,'r|gz') as t:
        for m in t:
            n=m.name.removeprefix('./')
            if n not in remaining: continue
            assert m.isfile(), n
            p=dst/n; p.parent.mkdir(parents=True,exist_ok=True)
            with t.extractfile(m) as src, p.open('wb') as f:
                import shutil
                shutil.copyfileobj(src,f)
            remaining.remove(n)
    assert not remaining,remaining
    assert (dst/'exit_code.txt').read_text().strip()=='0'

p={'exit_code.txt','paired_light_summary.json'}; c={'exit_code.txt','convergence_summary.json'}
for pose in poses:
    p.add(f'reference/fresh/{pose}/state.xml')
    p.update(f'fresh/{pose}/{f}' for f in ('mj_base.png','mj_dome_off.png'))
    c.update(f'fresh/{pose}/{f}' for f in ('light_inventory.json','base_LdrColor.npz','dome_off_LdrColor.npz'))
extract(paired,'paired',p); extract(conv,'conv',c)
assert len(json.loads((root/'conv/convergence_summary.json').read_text())['rows'])==3
