import sys;sys.path.insert(0,'C:/GitHub/FtcRobotController/tools')
import numpy as np,cv2
from scipy.optimize import least_squares
A=[("footL",(47.27,52.5,0),(481,447),2),("footR",(96.7,52.5,0),(758,446),2),("footRb",(96.7,91.5,0),(702,405),2),
("cor",(144,144,0),(795,374),2),("corT",(144,144,12),(796,342),2),("corL",(0,144,0),(343,381),2),("corLT",(0,144,12),(343,343),2),
("f1b",(48,141,'B'),(509,377),8),("f1t",(48,141,'T'),(507,316),8),("f2b",(141,96,'B'),(873,397),8),("f2t",(141,96,'T'),(870,316),8),
("f3t",(96,3,'T'),(960,357),4),("f4b",(3,48,'B'),(148,477),8),("f4t",(3,48,'T'),(150,330),6)]
def rm(v):return cv2.Rodrigues(np.asarray(v,float).reshape(3,1))[0]
def proj(X,p):
    q=(np.atleast_2d(X)-p[4:7])@rm(p[1:4]).T;x=q[:,0]/q[:,2];y=q[:,1]/q[:,2];r=x*x+y*y;d=1+p[7]*r
    return np.c_[640+p[0]*x*d,360+p[0]*y*d]
def pts(p):return np.array([[a[0],a[1],{'B':p[8],'T':p[9]}.get(a[2],a[2])] for _,a,_,_ in A],float)
U=np.array([a[2] for a in A],float);S=np.array([a[3] for a in A],float)
def res(p):return np.r_[((proj(pts(p),p)-U)/S[:,None]).ravel(),p[7]/.1]
def look(pos,to):
    z=np.array(to,float)-pos;z/=np.linalg.norm(z);x=np.cross(z,[0,0,1]);x/=np.linalg.norm(x);y=np.cross(z,x)
    return cv2.Rodrigues(np.array([x,y,z]))[0].ravel()
def solve():
    best=None
    for f in(800,1100):
        for x in(20,50,80,110):
            for y in(-30,-80):
                r=least_squares(res,np.r_[f,look(np.array([x,y,40.]),(95,70,30)),x,y,40,0,2,25],loss='soft_l1',x_scale=[100,.1,.1,.1,10,10,10,.05,3,3],max_nfev=200)
                if best is None or r.cost<best.cost:best=r
    return best
if __name__=='__main__':
    b=solve();p=b.x;sd=np.sqrt(np.diag(np.linalg.pinv(b.jac.T@b.jac)));np.save('out3/cam.npy',p)
    print('cost %.1f f %.0f pos %s k %.3f flower %s sd %s'%(b.cost,p[0],p[4:7].round(1),p[7],p[8:].round(1),sd[[0,4,5,6]].round(1)))
    for a,e in zip(A,proj(pts(p),p)-U):print(a[0],e.round(1))
    for n,X in dict(robotpose=(120.35,21.18,13),robfloor=(120.35,21.18,0),redgoal=(59.375,55.5,53),bluegoal=(84.6,55.5,53)).items():print(n,proj(X,p)[0].round(0))
    # floor position of the robot from its wheel/bottom pixels
    R=rm(p[1:4])
    for u,z in(((1001,522),0),((1106,532),0),((1121,418),18),((1107,520),9)):
        r=np.array([(u[0]-640)/p[0],(u[1]-360)/p[0],1])@R;s=(z-p[6])/r[2];print('pixel',u,'at z',z,(p[4:7]+r*s).round(1))
