import numpy as np,sys
from lm import *
S=sys.argv[1]
# (X,Y,Z)->(u,v) ; Z 'T'/'B' = unknown flower top/bottom heights
P=[[((144,0,12),(1013,539)),((144,0,0),(1027,656)),((47.27,91.5,0),(166,561)),((96.7,91.5,0),(452,548)),
    ((96,3,'B'),(529,664)),((96,3,'T'),(533,434)),((48,141,'B'),(237,512)),((48,141,'T'),(241,439))],
   [((144,0,12),(1097,476)),((144,0,0),(1105,592)),((47.27,91.5,0),(265,490)),((96.7,91.5,0),(525,482)),
    ((96,3,'B'),(610,592)),((96,3,'T'),(608,373)),((48,141,'B'),(322,446)),((48,141,'T'),(322,380)),((0,144,12),(117,424)),((0,144,0),(102,470))]]
# lines: (point,dir) -> image points
top=12
L=[[(((0,144,12),(1,0,0)),[(5,486),(350,481),(540,478)]),(((0,144,0),(1,0,0)),[(90,533),(350,524),(490,518)]),(((144,0,12),(0,1,0)),[(700,492),(900,520)]),
    (((144,0,0),(0,1,0)),[(800,579),(930,624)]),(((0,0,12),(1,0,0)),[(5,602),(500,570),(800,549)]),(((0,0,0),(1,0,0)),[(720,692),(950,662)])],
   [(((0,144,12),(1,0,0)),[(125,422),(450,417),(590,415)]),(((0,144,0),(1,0,0)),[(110,470),(350,461),(550,454)]),(((144,0,12),(0,1,0)),[(800,434),(1000,460)]),
    (((144,0,0),(0,1,0)),[(880,520),(1030,565)]),(((0,0,12),(1,0,0)),[(5,534),(500,502),(850,483)]),(((0,0,0),(1,0,0)),[(150,692),(720,632),(950,607)])]]
def proj(X,c,f,k):
    R=rmat(c[:3]); q=(np.atleast_2d(X)-c[3:6])@R.T
    x=q[:,0]/q[:,2]; y=q[:,1]/q[:,2]; r=x*x+y*y; d=1+k*r
    return np.c_[640+f*x*d,360+f*y*d]
def res(p):
    f,k,hb,ht=p[:4]; o=[]
    for n in(0,1):
        c=p[4+6*n:10+6*n]
        X=np.array([[a[0],a[1],{'B':hb,'T':ht}.get(a[2],a[2])] for a,_ in P[n]],float)
        o.append(((proj(X,c,f,k)-np.array([b for _,b in P[n]]))/3).ravel())
        for (p0,d),pts in L[n]:
            p0=np.array(p0,float); d=np.array(d,float)
            s=np.linspace(2,142,60); q=proj(p0+s[:,None]*d,c,f,k)
            for u in np.array(pts,float):
                i=np.argmin(((q-u)**2).sum(1)); i=min(max(i,1),58); t=q[i+1]-q[i-1]; t/=np.hypot(*t)+1e-9; w=u-q[i]
                o.append([(w[0]*t[1]-w[1]*t[0])/2.5])
        o.append([(c[5]-20)/0.7])
    return np.concatenate(o)
def look(pos,to):
    z=np.array(to,float)-pos; z/=np.linalg.norm(z); x=np.cross(z,[0,0,1]); x/=np.linalg.norm(x); y=np.cross(z,x)
    return np.r_[rvec(np.array([x,y,z])),pos]
if __name__=='__main__':
    best=None
    for f0 in(700,1000):
        for x0 in(90,130):
            for y0 in(-40,-80):
                c=look(np.array([x0,y0,25.]),(95,60,40))
                try: q=lm(res,np.r_[f0,0,5,25,c,c],it=60)
                except Exception as e: continue
                print(f0,x0,y0,round(q[2],1))
                if best is None or q[2]<best[2]: best=q
    p=best[0]; np.save(S+'/v/cam.npy',p)
    print('cost',best[2],'f %.0f k %.3f flower bottom %.1f top %.1f'%tuple(p[:4]),'sd',best[3][:4].round(3))
    for n in(0,1):
        c=p[4+6*n:10+6*n]; print('cam',n,c[3:6].round(1),'sd',best[3][7+6*n:10+6*n].round(1))
        X=np.array([[a[0],a[1],{'B':p[2],'T':p[3]}.get(a[2],a[2])] for a,_ in P[n]],float)
        print((proj(X,c,p[0],p[1])-np.array([b for _,b in P[n]])).round(1).tolist())
