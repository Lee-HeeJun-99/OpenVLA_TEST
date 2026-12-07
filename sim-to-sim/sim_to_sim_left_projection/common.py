# Pixel centers deliberately avoid clipping at image boundaries.
POINTS=[(u,v) for v in (45,360,675) for u in (45,640,1235)]
CASES={'baseline':None,'near_out':.04,'near_in':.06,'mid':1.,'far_in':90.,'far_out':110.}
K_REF=504.761889
HALF_PX=12
