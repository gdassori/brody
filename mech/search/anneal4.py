import sys
from search2 import *
THR=float(sys.argv[1]); STEPS=int(sys.argv[2]); YMID=float(sys.argv[4]); SEATLEG=4.0
def cost(par):
    pw=eval_pairs(par)
    sw,ss,ymin,Le,We=eval_seats(par)
    v=max(0,THR-pw)+max(0,SEATLEG-sw)+max(0,3-ss)+max(0,YMID-ymin)+max(0,Le-250)+max(0,We-250)
    return Le*We/1000+40*v,v,Le,We,pw
def chain(seed):
    rng=random.Random(seed); cp=[(0,1),(1,0)][seed%2]; t0=time.time()
    par=[72,106,29,1,53,70,43,0,-61,-47]
    par=[p+rng.gauss(0,3) if i not in (3,7) else p for i,p in enumerate(par)]
    cur=par; cc=cost(cur); bf=None
    sig=[5,5,5,0,5,5,5,0,20,20]
    for it in range(STEPS):
        T=4*(1-it/STEPS)+0.2
        new=list(cur); k=rng.randrange(10)
        if k in (3,7): continue
        new[k]+=rng.gauss(0,sig[k])
        if rng.random()<0.3:
            k2=rng.randrange(10)
            if k2 not in (3,7): new[k2]+=rng.gauss(0,sig[k2])
        if new[0]<new[4]+10: continue
        nc=cost(new)
        if nc[0]<cc[0] or rng.random()<math.exp(-(nc[0]-cc[0])/T):
            cur,cc=new,nc
            if bf is None or cc[0]<bf[0][0]: bf=(cc,list(cur))
    return bf
if __name__=='__main__':
    t=time.time()
    with Pool(14) as p: r=p.map(chain,range(14))
    r=[x for x in r if x]; r.sort(key=lambda x:x[0][0])
    print(len(r),time.time()-t)
    for cc,par in r: print('v',round(cc[1],2),round(cc[2]),round(cc[3]),round(cc[4],1),[round(float(v),1) for v in par])
    json.dump([[list(cc),par] for cc,par in r],open('res3.json','w'))
