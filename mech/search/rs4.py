import sys
sys.argv=['x','0','0','6.0']
from search2 import *
THR=7.0
def f(seed):
    rng=random.Random(seed); out=[]
    t0=time.time()
    while time.time()-t0<170:
        c1,c2=rng.randint(0,1),rng.randint(0,1)
        par=[rng.uniform(20,150),rng.uniform(50,150),rng.uniform(-10,90),c1,rng.uniform(0,100),rng.uniform(50,150),rng.uniform(-10,80),c2,0,0]
        par[8]=par[2]-90; par[9]=par[6]-90
        if par[0]<par[4]+15: continue
        if eval_pairs(par,early=THR)<THR: continue
        # size from seats with psi=0 as rough extents
        sw,ss,ymin,Le,We=eval_seats(par)
        out.append((Le*We,Le,We,par,sw,ss,ymin))
    return out
if __name__=='__main__':
    with Pool(14) as p: r=p.map(f,range(14))
    g=sorted([x for l in r for x in l],key=lambda x:max(x[1],x[2])); print(len(g))
    for x in g[:10]: print(round(x[1]),round(x[2]),[round(float(v)) for v in x[3]],round(x[4],1),round(x[5],1),round(x[6]))
