import sys;sys.path.insert(0,'C:/GitHub/FtcRobotController/tools')
import numpy as np,shotvideo as sv,cam
from scipy.optimize import least_squares
# pinhole camera (k=0), as shotvideo uses
cam_k=cam.solve().x
r=least_squares(lambda q:cam.res(np.r_[q[:7],0,q[7:]])[:-1],np.delete(cam_k,7),loss='soft_l1',x_scale=[100,.1,.1,.1,10,10,10,3,3])
q=r.x;C=dict(f=q[0],rot=q[1:4],pos=q[4:7],cx=640,cy=360);print('pinhole f %.0f pos %s cost %.1f'%(q[0],q[4:7].round(1),r.cost))
T=np.load('out/tr.npy',allow_pickle=True);use=[0,2,3,4];END=[195,352,362,370]
def run(robot,goal,lab,**kw):
    B=[]
    for i,e in zip(use,END):
        t=T[i].astype(float);t=t[(t[:,0]>=t[0,0]+6)&(t[:,0]<=e)]
        # drop anything after contact: keep up to 2/3 px smooth
        B.append(dict(t=t[:,0]/240,px=t[:,1:3],cam=C,robot=np.array(robot,float),goal=np.array(goal,float)))
    f=sv.fit_flights(B,**kw)
    print('\n',lab,kw,'kd %.2e g %.0f'%(f['kd'],f['g']),'rms px',np.round(f['rms'],2))
    for i in range(4):
        o=[]
        for z in(16,20):
            a=sv.at_release(f,i,z);o.append('z%d %.0f in/s (%.2f m/s) %.1f deg'%(z,a[0],a[0]*.0254,a[1]) if a else 'z%d -'%z)
        l=f['launch'][i];tt,xs,vs=sv.fly(f['X0'][i:i+1],f['V0'][i:i+1],1.0,f['kd'],f['kl']);k=xs[:,0,2].argmax()
        s=(xs[:,0]-np.r_[robot,0])@f['axes'][i][0];pr=sv.project(xs[:,0][:1],C)
        print('  ball',i+1,o,'side %.1f turn %.1f apex %.0f in at %.0f in; start %s'%(l[1],l[5],xs[k,0,2],s[k],f['X0'][i].round(1)))
    X=f['X0'][0]+f['axes'][0][0]*25+np.r_[0,0,25];dep=((X-C['pos'])@sv.rmat(C['rot']).T)[2];print('  depth mid-path %.0f in -> 2.8 in ball = %.1f px'%(dep,C['f']*2.8/dep))
    return f
if __name__=='__main__':
    P=(120.35,21.18);h=np.radians(137.97);G=np.array(P)+50*np.r_[np.cos(h),np.sin(h)]
    run(P,G,'pose+heading');run(P,G,'pose+heading',free_g=True)
    P2=(117,17);G2=np.array(P2)+50*np.r_[np.cos(h),np.sin(h)];run(P2,G2,'pose 5in nearer',free_g=True)
    run(P,(59.375,55.5),'toward red goal',free_g=True)
