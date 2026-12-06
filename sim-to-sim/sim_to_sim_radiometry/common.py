# Shared geometry and diagnostic inputs; no fitted values.
LEVELS=[0.02,0.05,0.18,0.5,0.8]
XS=[-0.8,-0.4,0,0.4,0.8]
WIDTH=1280; HEIGHT=720; Z=3.; FOCAL=504.761889
# Camera vertical FOV is computed from identical projection.
import math
FOV=math.degrees(2*math.atan(HEIGHT/(2*FOCAL)))
CASES=[dict(name='dark',key=0,dome=0),dict(name='key_half',key=992.5,dome=0),dict(name='key',key=1985,dome=0),dict(name='key_double',key=3970,dome=0),dict(name='dome_half',key=0,dome=277.5),dict(name='dome',key=0,dome=555),dict(name='dome_double',key=0,dome=1110),dict(name='both',key=1985,dome=555),dict(name='source_tint',key=1985,dome=555,tint=True),dict(name='emission',key=0,dome=0,emission=True)]
KEY_DIR=(0.6125710384,0.2712806794,-0.7424038765)
KEY_COLOR=(1,.94,.84); DOME_COLOR=(.82,.88,1)

# Independent tone and exposure probes; no brightness fitting.
original=CASES
CASES=[dict(c,name=c['name']+'_'+tone,tone=tone,ev=0) for tone in ('linear','aces') for c in original]
for tone in ('linear','aces'):
 for name in ('key','emission'):
  c=next(c for c in original if c['name']==name)
  for ev in (-2,-1,1,2):
   CASES.append(dict(c,name=f'{name}_{tone}_ev{ev:+d}',tone=tone,ev=ev))
CASES.append(dict(next(c for c in original if c['name']=='emission'),name='emission_linear_gamma_off',tone='linear',ev=0,gamma=False,isaac_only=True))

CASES=[dict(name=n,key=k,dome=d,emission=e,ev=ev,tone='linear') for n,k,d,e,ev in [
 ('dark',0,0,False,0),('key_a',1985,0,False,0),('key_high',19850,0,False,0),('key_higher',793999,0,False,0),('key_b',1985,0,False,0),('key_half',992.5,0,False,0),('key_double',3970,0,False,0),('key_c',1985,0,False,0),('dome',0,555,False,0),('dome_high',0,55500,False,0),('both',1985,555,False,0),('emission',0,0,True,0),('emission_half',0,0,True,-1),('emission_double',0,0,True,1),('key_exp_half',1985,0,False,-1),('key_exp_double',1985,0,False,1),('key_d',1985,0,False,0)]]
