import json
import numpy as np
import mujoco as mj
from PIL import Image
CLASSES=['background','robot','gripper','table_top','table_legs','floor','red','yellow','blue','unknown']
PALETTE=np.array([[0,0,0],[90,130,200],[190,90,180],[150,100,40],[110,110,110],[40,160,70],[230,30,30],[230,210,30],[30,80,240],[255,0,255]],dtype=np.uint8)
def iclass(label):
    if isinstance(label,str): p=label.lower()
    else: p=json.dumps(label).lower()
    if p in ('background','unlabelled','unlabeled'): return 0 if p=='background' else 9
    if '/world/a0509/' in p:
        return 2 if 'tool1_1' in p or 'tool1_2' in p else 1
    if '/world/environment/table/top' in p: return 3
    if '/world/environment/table/leg' in p: return 4
    if '/world/groundplane' in p: return 5
    for key,c in [('cube_7cm',6),('yellowcube',7),('bluecube',8)]:
        if '/world/'+key in p or '/world/environment/objects/'+key in p: return c
    return 9

def mclass(m,g):
    name=mj.mj_id2name(m,mj.mjtObj.mjOBJ_GEOM,g) or ''
    body=mj.mj_id2name(m,mj.mjtObj.mjOBJ_BODY,int(m.geom_bodyid[g])) or ''
    if name=='Top': return 3
    if name.startswith('Leg'): return 4
    if name=='floor': return 5
    if body in ('Cube_7cm','YellowCube','BlueCube'): return {'Cube_7cm':6,'YellowCube':7,'BlueCube':8}[body]
    if body in ('tool1_1','tool1_2'): return 2
    if body=='base' or body.startswith('link_'): return 1
    return 9

def compare_masks(m,seg,idir,stem,ref,rgb,odir):
    ids=np.load(idir/(stem+'_ids.npy'),allow_pickle=False)
    labels=json.loads((idir/(stem+'_labels.json')).read_text())
    a=np.full(ids.shape,9,np.uint8); b=np.full(ids.shape,9,np.uint8)
    mapping={}
    for val in np.unique(ids):
        label=labels.get(str(int(val)), 'missing'); c=iclass(label); a[ids==val]=c
        mapping[str(int(val))]={'label':label,'class':CLASSES[c],'pixels':int(np.sum(ids==val))}
    b[seg[:,:,0]<0]=0
    for g in np.unique(seg[:,:,0][seg[:,:,1]==int(mj.mjtObj.mjOBJ_GEOM)]):
        if 0<=g<m.ngeom: b[(seg[:,:,0]==g)&(seg[:,:,1]==int(mj.mjtObj.mjOBJ_GEOM))]=mclass(m,int(g))
    e=np.abs(ref.astype(np.float32)-rgb.astype(np.float32))/255
    result={}
    for i,name in enumerate(CLASSES):
        aa=a==i; bb=b==i; both=aa&bb; union=aa|bb
        result[name]={'isaac_pixels':int(aa.sum()),'mujoco_pixels':int(bb.sum()),'intersection_pixels':int(both.sum()),'iou':float(both.sum()/union.sum()) if union.any() else None,'rgb_mae_overlap':float(e[both].mean()) if both.any() else None,'rgb_mae_overlap_channels':e[both].mean(axis=0).tolist() if both.any() else None}
    for tag,mask in [('isaac',a),('mujoco',b)]:
        Image.fromarray(PALETTE[mask]).save(odir/(stem+'_'+tag+'_classes.png'))
    known=(a!=9)&(b!=9); same=(a==b)&known; different=(a!=b)&known
    return {'classes':result,'isaac_id_mapping':mapping,'known_fraction':float(known.mean()),'same_class_fraction':float(same.mean()),'different_class_fraction':float(different.mean()),'mae_same_class':float(e[same].mean()) if same.any() else None,'mae_different_class':float(e[different].mean()) if different.any() else None,'mapping_review_required':True,'exact_rgb_mask_sync_verified':False}
