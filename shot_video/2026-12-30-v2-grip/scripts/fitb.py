import sys;sys.path.insert(0,'C:/GitHub/FtcRobotController/tools')
import numpy as np,shotvideo as sv,camb as cam
from scipy.optimize import least_squares
ck=cam.solve().x
r=least_squares(lambda q:cam.res(np.r_[q[:7],0,q[7:]])[:-1],np.delete(ck,7),loss='soft_l1',x_scale=[100,.1,.1,.1,10,10,10,3,3]);q=r.x
C=dict(f=q[0],rot=q[1:4],pos=q[4:7],cx=640,cy=360);print('pinhole f %.0f pos %s cost %.1f flower %s'%(q[0],q[4:7].round(1),r.cost,q[7:].round(1)))
T=np.load('out2/tr.npy',allow_pickle=True)
def go(P,h,parts,lab,**kw):
    hr=np.radians(h);G=np.array(P)+70*np.r_[np.cos(hr),np.sin(hr)];B=[]
    for p in parts:
        t=np.concatenate([T[i][(T[i][:,0]>=a)&(T[i][:,0]<=b)] for i,a,b in p]).astype(float);t=t[t[:,2]>9]
        t=t[np.argsort(t[:,0])];B.append(dict(t=t[:,0]/240,px=t[:,1:3],cam=C,robot=np.array(P,float),goal=G))
    f=sv.fit_flights(B,**kw);print('\n',lab,kw,'kd %.2e g %.0f'%(f['kd'],f['g']),'rms',np.round(f['rms'],2))
    for i in range(len(B)):
        a=[sv.at_release(f,i,z) for z in(16,20)];l=f['launch'][i]
        tt,xs,vs=sv.fly(f['X0'][i:i+1],f['V0'][i:i+1],1.2,f['kd'],f['kl'],g=f['g']);x=xs[:,0];k=x[:,2].argmax();s=(x-np.r_[P,0])@f['axes'][i][0]
        z66=np.interp(66,s,x[:,2]);print('  ball',i+1,' '.join('z%d %.2f m/s %.1f deg'%(z,c[0]*.0254,c[1]) for z,c in zip((16,20),a) if c),'side %.1f turn %.1f apex %.0f at %.0f; height at 66 in: %.0f; range at floor %.0f'%(l[1],l[5],x[k,2],s[k],z66,np.interp(0,-x[k:,2],s[k:]) if x[-1,2]<0 else -1))
if __name__=='__main__':
    asc=[[(0,19,76),(2,80,99)],[(1,34,125)],[(4,154,213)],[(5,246,322)]]
    P=(119.37,18.94);P2=(116,15)
    j=[a for a in sys.argv[1:]]
    if j[0]=='1':go(P,150.2,asc,'ascents, pose');go(P,150.2,asc,'ascents, pose',free_g=True)
    if j[0]=='2':go(P2,150.2,asc,'ascents, 5 in nearer');go(P2,150.2,asc,'ascents, 5 in nearer',free_g=True)
    if j[0]=='3':
        full=[asc[0]+[(3,150,255)],asc[1],asc[2]+[(7,330,415)],asc[3]+[(8,384,460)]]
        go(P,150.2,full,'with descents',free_g=True)
