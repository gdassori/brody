import numpy as np, math, random, time, sys, json, os
RNG=float(os.environ.get('RNG','35'))
from scipy.spatial import cKDTree
from multiprocessing import Pool
Z=np.load('cloud.npz')
def vox(p,s):
    k=np.floor(p/s).astype(np.int64); _,i=np.unique(k,axis=0,return_index=True); return p[i]
VOX=float(sys.argv[3]) if len(sys.argv)>3 else 5.0
C={n:vox(Z[n],VOX) for n in ('standing','rest')}
def rz(p,deg):
    a=math.radians(deg); c,s=math.cos(a),math.sin(a)
    return p@np.array([[c,s,0],[-s,c,0],[0,0,1]])
def seatbox(step=3.0):
    xs=np.arange(-38.3,13.51,step); ys=np.arange(-15.7,15.71,step); zs=np.arange(-20,30.1,step)
    g=np.array(np.meshgrid(xs,ys,zs)).reshape(3,-1).T
    s=(g[:,0]<=-38.2)|(g[:,0]>=13.4)|(np.abs(g[:,1])>=15.6)|(g[:,2]<=-19.9)|(g[:,2]>=29.9)
    return g[s]
SEAT=seatbox()
def refl_y(q): r=q.copy(); r[:,1]=-r[:,1]; return r
def place_leg(p,spec,omega):
    x,y,a,flip=spec
    q=p.copy()
    if flip: q[:,1]=-q[:,1]
    q=rz(q,90-a); q[:,0]+=x; q[:,1]+=y
    if omega:
        q[:,0]-=x; q[:,1]-=y; q=rz(q,omega); q[:,0]+=x; q[:,1]+=y
    return q
def specs(par):
    x1,y1,a1,c1,x2,y2,a2,c2=par[:8]
    return {'L1':(x1,y1,a1,c1),'L2':(x2,y2,a2,c2),'L3':(-x2,y2,-a2,1-c2),'L4':(-x1,y1,-a1,1-c1)}
NAMES=['L1','L2','L3','L4','R4','R3','R2','R1']
def world(par,name,case,theta):
    sp=specs(par)[name.replace('R','L')]
    q=place_leg(C[case],sp,-theta)
    return refl_y(q) if name[0]=='R' else q
def seat_world(par,name):
    sp=specs(par)[name.replace('R','L')]; x,y,a,flip=sp
    ps=par[8] if name[1] in '14' else par[9]
    if name[1] in '34': ps=-ps
    q=rz(SEAT,ps); q=rz(q,90-a); q[:,0]+=x; q[:,1]+=y
    return refl_y(q) if name[0]=='R' else q
def gate(A,B,m=12):
    return (A[:,0].min()>B[:,0].max()+m or B[:,0].min()>A[:,0].max()+m or A[:,1].min()>B[:,1].max()+m or B[:,1].min()>A[:,1].max()+m)
RING=[(NAMES[i],NAMES[(i+1)%8]) for i in range(8)]
import itertools
ALLP=list(itertools.combinations(NAMES,2))
def pair_cases(p,q):
    out=[('standing',0,0),('rest',0,0)]
    if (p,q) in RING or (q,p) in RING:
        out+=[('standing',RNG,-RNG),('standing',-RNG,RNG)]
    return out
def eval_pairs(par,early=None):
    worst=1e9; cache={}
    def get(n,case,t):
        k=(n,case,t)
        if k not in cache: cache[k]=world(par,n,case,t)
        return cache[k]
    for p,q in ALLP:
        for case,tp,tq in pair_cases(p,q):
            A=get(p,case,tp); B=get(q,case,tq)
            if gate(A,B): continue
            dd=cKDTree(A).query(B,k=1)[0].min()
            worst=min(worst,dd)
            if early is not None and dd<early: return dd
    return worst
def eval_seats(par):
    S={n:seat_world(par,n) for n in NAMES}
    trees={n:cKDTree(S[n]) for n in NAMES}
    sw=1e9
    for n in NAMES:
        for case in ('standing','rest'):
            for t in np.linspace(-RNG,RNG,11):
                A=world(par,n,case,t); A=A[A[:,2]>-20.5]
                for m in NAMES:
                    if gate(A,S[m],8): continue
                    sw=min(sw,trees[m].query(A,k=1)[0].min())
    ss=1e9
    for i,n in enumerate(NAMES):
        for m in NAMES[i+1:]:
            if gate(S[n],S[m],8): continue
            ss=min(ss,trees[n].query(S[m],k=1)[0].min())
    ymin=min(np.abs(S[n][:,1]).min() for n in NAMES)
    ex=max(np.abs(S[n][:,0]).max() for n in NAMES)+2; ey=max(np.abs(S[n][:,1]).max() for n in NAMES)+2
    return sw,ss,ymin,2*ex,2*ey
