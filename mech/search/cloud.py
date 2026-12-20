import sys, numpy as np, warnings; warnings.filterwarnings("ignore")
sys.path.insert(0,'/home/guido/src/personal/brody/.claude/worktrees/agent-a14624e2b3239cbf3/mech')
import leg as L
from dims import poses
b=L.Built(); d=b.d; P=poses(d)
def sample(shape, step=3.0):
    vs,tr=shape.tessellate(0.3,0.3)
    V=np.array([[v.x,v.y,v.z] for v in vs]); out=[V]
    for a,bb,c in tr:
        A,B,C=V[a],V[bb],V[c]
        m=max(np.linalg.norm(B-A),np.linalg.norm(C-B),np.linalg.norm(A-C))
        n=int(np.ceil(m/step))
        if n<=1: continue
        for i in range(n+1):
            for j in range(n+1-i):
                if i+j==0 or (i==n) or (j==n): continue
                out.append(((A*(n-i-j)+B*i+C*j)/n)[None])
    return np.vstack(out)
res={}
for nm in ('standing','rest'):
    f,t=P[nm]
    sol=L.pose_solids(b,f,t)
    pts=[sample(s) for n,s in sol.items() if n!='body']
    res[nm]=np.vstack(pts); print(nm,res[nm].shape)
np.savez('/tmp/claude-1000/s/219474757725/scratchpad/t32a/cloud.npz',**res)
