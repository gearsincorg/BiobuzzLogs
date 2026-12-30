import sys;sys.path.insert(0,'C:/GitHub/FtcRobotController/tools')
import numpy as np,shotvideo as sv,camc as cam
from scipy.optimize import least_squares
ck=cam.solve().x
C=dict(f=ck[0],rot=ck[1:4],pos=ck[4:7],cx=640,cy=360);K=ck[7];print('f %.0f k %.3f pos'%(ck[0],K),ck[4:7].round(1))
def und(u):
    d=(u-[640,360])/ck[0];x=d.copy()
    for _ in range(30):x=d/(1+K*(x**2).sum(1))[:,None]
    return x*ck[0]+[640,360]
T=np.load('out3/tr.npy',allow_pickle=True)
def go(P,h,parts,lab,**kw):
    hr=np.radians(h);G=np.array(P)+70*np.r_[np.cos(hr),np.sin(hr)];B=[]
    for p in parts:
        t=np.concatenate([T[i][(T[i][:,0]>=a)&(T[i][:,0]<=b)] for i,a,b in p]).astype(float);t=t[t[:,2]>9]
        t=t[np.argsort(t[:,0])];B.append(dict(t=t[:,0]/240,px=und(t[:,1:3]),cam=C,robot=np.array(P,float),goal=G))
    f=sv.fit_flights(B,**kw);print('\n',lab,kw,'kd %.2e g %.0f'%(f['kd'],f['g']),'rms',np.round(f['rms'],2))
    for i in range(len(B)):
        a=[sv.at_release(f,i,z) for z in(16,20)];l=f['launch'][i]
        tt,xs,vs=sv.fly(f['X0'][i:i+1],f['V0'][i:i+1],1.2,f['kd'],f['kl'],g=f['g']);x=xs[:,0];k=x[:,2].argmax();s=(x-np.r_[P,0])@f['axes'][i][0]
        z66=np.interp(66,s,x[:,2]);print('  ball',i+1,' '.join('z%d %.2f m/s %.1f deg'%(z,c[0]*.0254,c[1]) for z,c in zip((16,20),a) if c),'side %.1f turn %.1f apex %.0f at %.0f; height at 66 in: %.0f; range at floor %.0f'%(l[1],l[5],x[k,2],s[k],z66,np.interp(0,-x[k:,2],s[k:]) if x[-1,2]<0 else -1))
if __name__=='__main__':
    asc=[[(0,22,99),(1,105,128)],[(4,160,268)],[(5,193,300)],[(6,232,335)]]
    j=sys.argv[1]
    if j=='1':go((116,15),150.2,asc,'same basis as before, fixed g')
    if j=='2':go((116,15),150.2,asc,'same basis as before',free_g=True)
    if j=='3':go((116,15),144.4,asc,'aimed at red goal',free_g=True)
    if j=='4':go((119.37,18.94),150.2,asc,'old logged pose',free_g=True)
