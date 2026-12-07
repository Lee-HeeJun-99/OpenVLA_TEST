import os,sys,json,textwrap,ast,linecache
from pathlib import Path
original=Path(os.environ['ISAAC_A0509_ROOT'])/'app/a0509_control_app.py'
source=original.read_text(); needle='            smoke_report = runtime.smoke_report(include_plan=args.smoke_plan)'
assert source.count(needle)==1
# Change only the SimulationApp constructor, preserving all original arguments.
mode=os.environ.get('ZERO_DELAY_MODE','experience')
if mode=='experience':
    root=Path(os.environ['ISAAC_SIM_ROOT'])
    candidates=[root/'apps/omni.isaac.sim.zero_delay.python.kit',root/'apps/isaacsim.exp.base.zero_delay.kit']
    kit=next((x for x in candidates if x.is_file()),None)
    if kit is None: raise RuntimeError(f'Zero delay experience not found: {candidates}')
    tree=ast.parse(source)
    calls=[n for n in ast.walk(tree) if isinstance(n,ast.Call) and isinstance(n.func,ast.Name) and n.func.id=='SimulationApp']
    assert len(calls)==1, f'Expected one SimulationApp call, found {len(calls)}'
    call=calls[0]; assert len(call.args)<=1 and not any(k.arg in ('experience',None) for k in call.keywords), 'Existing experience or kwargs require inspection'
    lines=source.splitlines(keepends=True)
    # AST columns are byte offsets, so use bytes for the insertion.
    raw=source.encode(); offset=sum(len(x.encode()) for x in lines[:call.end_lineno-1])+call.end_col_offset-1
    assert raw[offset:offset+1]==b')'
    prefix=b'' if not (call.args or call.keywords) or raw[:offset].rstrip().endswith(b',') else b','
    source=(raw[:offset]+prefix+b' experience='+repr(str(kit)).encode()+raw[offset:]).decode()
    print('ZERO_DELAY_EXPERIENCE:',kit,flush=True)
    Path(os.environ['RESPONSE_DIR'],'experience.txt').write_text(str(kit)+'\n'+kit.read_text())
else: raise RuntimeError('Unsupported mode: '+mode)
mode=os.environ.get('S2S_ISAAC_MODE','audit')
assert mode in ('audit','pose','sync','fixed')
inj=(Path(__file__).parent/(mode+'_injection.py')).read_text()
source=source.replace(needle,textwrap.indent(inj,'            ')+'\n'+needle)
sys.argv[0]=str(original);sys.path.insert(0,str(original.parent))
linecache.cache[str(original)]=(len(source.encode()),None,source.splitlines(keepends=True),str(original))
exec(compile(source,str(original),'exec'),{'__name__':'__main__','__file__':str(original),'os':os,'Path':Path,'json':json})
