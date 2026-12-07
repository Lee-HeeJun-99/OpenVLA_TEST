import numpy as np
from scipy.ndimage import label, find_objects
def candidates_for(a):
    # Blind detector: never use the expected marker position to choose a component.
    a=a.astype(np.int16); mask=(a[:,:,0]-a[:,:,1]>35)&(a[:,:,2]-a[:,:,1]>35)
    l,n=label(mask); counts=np.bincount(l.ravel()); candidates=[]
    for i,sl in enumerate(find_objects(l),1):
        if sl is None: continue
        area=int(counts[i]); h=sl[0].stop-sl[0].start; w=sl[1].stop-sl[1].start
        if not (350<=area<=2200 and 16<=h<=65 and 16<=w<=65 and .55<=w/h<=1.8 and area/(w*h)>=.45): continue
        yy,xx=np.where(l[sl]==i); candidates.append((np.array([np.median(xx)+sl[1].start,np.median(yy)+sl[0].start]),area))
    return candidates,int(mask.sum())
def find(a):
    candidates,total=candidates_for(a)
    return (candidates[0][0],candidates[0][1],len(candidates)) if len(candidates)==1 else (None,total,len(candidates))
