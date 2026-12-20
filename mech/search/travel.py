import sys, numpy as np, math, warnings; warnings.filterwarnings("ignore")
sys.path.insert(0,'/home/guido/src/personal/brody/.claude/worktrees/agent-a14624e2b3239cbf3/mech')
sys.path.insert(0,'/tmp/claude-1000/s/219474757725/scratchpad/t32a')
import leg as L
from scipy.spatial import cKDTree
b=L.Built()
def sample(shape, step=3.0):
    vs,tr=shape.tessellate(0.4,0.4)
    V=np.array([[v.x,v.y,v.z] for v in vs]); out=[V]
    for a,bb,c in tr:
        A,B,C=V[a],V[bb],V[c]; m=max(np.linalg.norm(B-A),np.linalg.norm(C-B),np.linalg.norm(A-C)); n=int(np.ceil(m/step))
        for i in range(n+1):
            for j in range(n+1-i):
                if i+j==0 or i==n or j==n: continue
                out.append(((A*(n-i-j)+B*i+C*j)/n)[None])
    return np.vstack(out)
def rz(p,deg):
    a=math.radians(deg); c,s=math.cos(a),math.sin(a); return p@np.array([[c,s,0],[-s,c,0],[0,0,1]])
def seatbox(psi,gap):
    xs=np.arange(-38.3,13.51,2.5); ys=np.arange(-15.7,15.71,2.5); zs=np.arange(-20,-17+gap+3+0.1,2.5)
    g=np.array(np.meshgrid(xs,ys,zs)).reshape(3,-1).T
    return rz(g,psi)
fs=list(range(-60,91,15)); ts=list(range(-150,-19,10))
res={}
import pickle
clouds={}
for f in fs:
    for t in ts:
        sol=L.pose_solids(b,f,t); sol.pop('body')
        p=np.vstack([sample(s) for n,s in sol.items() if n in ('tibia','foot','bulb','tibia_servo','tibia_horn','cover_tibia','femur_link')])
        # thin
        k=np.floor(p/2.5).astype(int); _,i=np.unique(k,axis=0,return_index=True); clouds[(f,t)]=p[i]
pickle.dump(clouds,open('/tmp/claude-1000/s/219474757725/scratchpad/t32a/travel_clouds.pkl','wb'))
print('done',len(clouds))
