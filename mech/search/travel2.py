import sys, numpy as np, math, pickle
sys.path.insert(0,'/tmp/claude-1000/s/219474757725/scratchpad/t32a')
from scipy.spatial import cKDTree
clouds=pickle.load(open('/tmp/claude-1000/s/219474757725/scratchpad/t32a/travel_clouds.pkl','rb'))
def rz(p,deg):
    a=math.radians(deg); c,s=math.cos(a),math.sin(a); return p@np.array([[c,s,0],[-s,c,0],[0,0,1]])
def seatbox(psi,gap=44):
    xs=np.arange(-38.3,13.51,2.5); ys=np.arange(-15.7,15.71,2.5); zs=np.arange(-20,27.1,2.5)
    g=np.array(np.meshgrid(xs,ys,zs)).reshape(3,-1).T
    return rz(g,psi)
fs=sorted({k[0] for k in clouds}); ts=sorted({k[1] for k in clouds})
for psi in [float(a) for a in sys.argv[1:]]:
    tree=cKDTree(seatbox(psi))
    print('psi',psi,'  rows: femur; entries: minimal tibia (most folded) with clearance>=3 for coxa -35..35')
    for f in fs:
        okt=[]
        for t in ts:
            ok=True
            for th in range(-35,36,7):
                if tree.query(rz(clouds[(f,t)],th),k=1)[0].min()<3: ok=False;break
            okt.append(ok)
        # most folded t such that all t' >= t ok
        mt=None
        for t,o in zip(ts,okt):
            if all(okt[ts.index(t):]): mt=t;break
        print(f,mt, ''.join('#' if o else '.' for o in okt))
