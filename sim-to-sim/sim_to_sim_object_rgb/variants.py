import xml.etree.ElementTree as E
from pathlib import Path
import sys
here=Path(__file__).resolve().parent; out=Path(sys.argv[1]);out.mkdir(exist_ok=True,parents=True)
for name in ('baseline','table','finger','red','robot','combined'):
 t=E.parse(here/'combined.xml'); root=t.getroot(); asset=root.find('asset')
 def enabled(n):return name in (n,'combined')
 def rgb(g, fn):
  v=list(map(float,g.get('rgba','1 1 1 1').split()));g.set('rgba',' '.join(map(str,[min(1,max(0,x)) for x in fn(v[:3])]+[v[3]])))
 if enabled('table'):
  g=root.find('.//geom[@name="Top"]');rgb(g,lambda c:[c[0],c[1]*1.12,c[2]*1.36])
 if enabled('red'):
  for g in root.findall('.//body[@name="Cube_7cm"]/geom'):rgb(g,lambda c:[c[0]*1.4,c[1]+.18,c[2]+.13])
 for b in root.iter('body'):
  n=b.get('name','')
  for g in b.findall('geom'):
   if g.get('group')!='0':continue
   if enabled('finger') and n in ('tool1_1','tool1_2'):
    rgb(g,lambda c:[x*.65+.35 for x in c]); mat='finger_'+g.get('name');E.SubElement(asset,'material',name=mat,rgba=g.get('rgba'),emission='.25',specular='.2',shininess='.25');g.set('material',mat)
   if enabled('robot') and (n=='base' or n.startswith('link_')):rgb(g,lambda c:[c[0]*.98,c[1]*.95,c[2]*.96])
 t.write(out/(name+'.xml'),encoding='unicode')
