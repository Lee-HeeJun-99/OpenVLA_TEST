import math
LEVELS=[.02,.05,.18,.5,.8]
XS=[-.8,-.4,0,.4,.8]
WIDTH=1280; HEIGHT=720; Z=3.; FOCAL=504.761889
FOV=math.degrees(2*math.atan(HEIGHT/(2*FOCAL)))
KEY_COLOR=(1,.94,.84); DOME_COLOR=(.82,.88,1)
CASES=[]
for tone in ('linear','aces'):
 for scale in (.1,1.,4.,12.):
  CASES.append(dict(name=f'{tone}_{scale:g}',tone=tone,ev=0,key=0,dome=0,emission=True,scale=scale))
CASES += [dict(name='gamma_off',tone='linear',ev=0,key=0,dome=0,emission=True,scale=1.,gamma=False,isaac_only=True),dict(name='repeat_aces',tone='aces',ev=0,key=0,dome=0,emission=True,scale=1.),dict(name='dark',tone='linear',ev=0,key=0,dome=0,emission=False,scale=0.)]
