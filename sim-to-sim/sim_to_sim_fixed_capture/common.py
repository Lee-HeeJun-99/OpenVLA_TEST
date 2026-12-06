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


def srgb_encode(v):
 return 12.92*v if v <= .0031308 else 1.055*v**(1/2.4)-.055

# Independent holdout, predeclared coefficients from previous experiment only.
LEVELS=[.03,.11,.29,.62,.91]
KEY_SCALE=4.0752; DOME_SCALE=1.2862
CASES=[]
for name,key,dome,angle,rough in [
 ('dark',0,0,0,.5),('key_ref',1985,0,0,.5),('key_low',1490,0,0,.5),
 ('key_high',2980,0,0,.5),('key_angle30',1985,0,30,.5),('key_angle60',1985,0,60,.5),
 ('key_rough',1985,0,30,.8),('dome_ref',0,555,0,.5),('dome_low',0,410,0,.5),
 ('dome_high',0,830,0,.5),('dome_rough',0,555,0,.8),('both',1985,555,30,.5),
 ('key_repeat',1985,0,0,.5),('dome_repeat',0,555,0,.5)]:
 CASES.append(dict(name=name,key=key,dome=dome,angle=angle,rough=rough,tone='linear',ev=0))
