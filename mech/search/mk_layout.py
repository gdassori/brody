import sys
def write(path,x1,y1,a1,c1,x2,y2,a2,c2,p1,p2,L=250,W=250,gap=44,under_rest=8.0,limits=None):
    # c: 0 front bulk, 1 rear
    bulk=lambda c:'rear' if c else 'front'
    flip=lambda c:'front' if c else 'rear'
    rows=[('L1',1,x1,y1,a1,bulk(c1),p1),('R1',2,x1,-y1,a1,bulk(c1),p1),('L2',3,x2,y2,a2,bulk(c2),p2),('R2',4,x2,-y2,a2,bulk(c2),p2),
          ('L3',5,-x2,y2,-a2,flip(c2),-p2),('R3',6,-x2,-y2,-a2,flip(c2),-p2),('L4',7,-x1,y1,-a1,flip(c1),-p1),('R4',8,-x1,-y1,-a1,flip(c1),-p1)]
    s='[body]\nstatus="proposed"\nlength=%g\nwidth=%g\nplate_thickness=3.0\nplate_gap=%g\nunderside_standing=60.0\nunderside_rest=%g\n\n'%(L,W,gap,under_rest)
    s+='[leg]\nrest_femur_axis_height=%g\n\n'%(20+under_rest)
    if limits: s+='[limits]\nfemur=%s\ntibia=%s\n\n'%limits
    for n,i,x,y,a,b,p in rows:
        s+='[[legs]]\nname="%s"\nnumber=%d\nmount=[%.1f,%.1f]\nangle=%.1f\nseat_angle=%.1f\nbulk="%s"\n\n'%(n,i,x,y,a,p,b)
    open(path,'w').write(s)
if __name__=='__main__':
    v=[float(a) for a in sys.argv[2:]]
    write(sys.argv[1],*v[:4],*v[4:8],*v[8:10])
