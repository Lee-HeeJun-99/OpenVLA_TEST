import os,sys,json,textwrap
from pathlib import Path
original=Path(os.environ['ISAAC_A0509_ROOT'])/'app/a0509_control_app.py'
source=original.read_text(); needle='            smoke_report = runtime.smoke_report(include_plan=args.smoke_plan)'
assert source.count(needle)==1
inj=(Path(__file__).parent/'injection.py').read_text()
source=source.replace(needle,textwrap.indent(inj,'            ')+'\n'+needle)
sys.path.insert(0,str(Path(__file__).parent));sys.argv[0]=str(original);sys.path.insert(0,str(original.parent))
exec(compile(source,str(original),'exec'),{'__name__':'__main__','__file__':str(original),'os':os,'Path':Path,'json':json})
