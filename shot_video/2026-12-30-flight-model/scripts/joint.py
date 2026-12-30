import sys;sys.path.insert(0,'C:/GitHub/FtcRobotController/tools')
import numpy as np,csv,cv2,json
import shotvideo as sv
from scipy.optimize import least_squares
H=1/120
def und(u,f,k):
    d=(np.asarray(u,float)-[640,360])/f;x=d.copy()
    for _ in range(40):x=d/(1+k*(x**2).sum(1))[:,None]
    return x*f+[640,360]
def pin(p):return dict(f=p[0],rot=p[1:4],pos=p[4:7],cx=640,cy=360),p[7]
def load():
    B=[]
    c=np.load('v1/v/cam.npy');D=np.array([[float(x) for x in r] for r in list(csv.reader(open('C:/GitHub/BiobuzzLogs/shot_video/2026-12-29/data/tracks_px.csv')))[1:]])
    END=[[213,230,270,274],[172,185,287,283]];pose=[(119.65,20.04),(120.55,21.38)]
    for v in(0,1):
        cam=dict(f=c[0],rot=c[4+6*v:7+6*v],pos=c[7+6*v:10+6*v],cx=640,cy=360)
        for b in range(4):
            t=D[(D[:,0]==v+1)&(D[:,1]==b+1)&(D[:,2]<=END[v][b])]
            B.append(dict(clip=v,t=t[:,2]/240,px=und(t[:,3:5],c[0],c[1]),cam=cam,pose=pose[v],shooter='V1'))
    spec=[('out',(120.35,21.2),[[(0,73,176)],[(2,234,330)],[(3,260,338)],[(4,298,364)]]),
          ('out2',(119.4,18.9),[[(0,19,76),(2,80,99),(3,150,255)],[(1,34,125)],[(4,154,213),(7,330,428)],[(5,246,322),(8,384,495)]]),
          ('out3',(119.4,18.9),[[(0,22,99),(1,105,128)],[(4,160,268)],[(5,193,300)],[(6,232,335)]])]
    for n,(d,P,parts) in enumerate(spec):
        cam,k=pin(np.load(d+'/cam.npy'));T=np.load(d+'/tr.npy',allow_pickle=True)
        for p in parts:
            t=np.concatenate([T[i][(T[i][:,0]>=a)&(T[i][:,0]<=b)] for i,a,b in p]).astype(float);t=t[t[:,2]>9];t=t[np.argsort(t[:,0])]
            B.append(dict(clip=2+n,t=t[:,0]/240,px=und(t[:,1:3],cam['f'],k),cam=cam,pose=P,shooter='V2'))
    return B
AIM=[(59.375,55.5),(59.375,55.5),None,(59.375,55.5),(59.375,55.5)]
def fit(B,kd=None,kl=0.,spin=False,free_g=False,quiet=True,cut=None,psd=3.):
    """shared drag (and lift), a robot position shift per clip, a launch per ball. cut: use only the first `cut` s of each ball."""
    clips=sorted({b['clip'] for b in B});N=len(B)
    AX=[]
    for b in B:
        g=AIM[b['clip']] or (np.array(b['pose'])+50*np.array([np.cos(np.radians(137.97)),np.sin(np.radians(137.97))]))
        AX.append(sv.axes(np.array(b['pose'],float),g))
    sel=[(b['t']-b['t'][0]<=(cut or 9)) for b in B];tm=[b['t']-b['t'][0] for b in B]
    T=max(t[s][-1] for t,s in zip(tm,sel))+2*H
    nh=3+2*len(clips);p0=np.zeros(nh);p0[0]=1.7 if kd is None else kd*1e3;p0[2]=1;p0[1]=kl*1e3
    q0=[]
    for b,ax in zip(B,AX):
        c=b['cam'];ray=np.c_[(b['px']-[640,360])/c['f'],np.ones(len(b['px']))]@sv.rmat(c['rot']);r0=np.r_[b['pose'],0.]
        X=c['pos']+ray*(((r0-c['pos'])@ax[1])/(ray@ax[1]))[:,None];m=np.arange(len(X))<60;t=b['t'][m]-b['t'][0]
        s,z=np.polyfit(t,(X[m]-r0)@ax[0],2),np.polyfit(t,X[m,2],2);q0+=[s[2],0,z[2],np.hypot(s[1],z[1]),np.degrees(np.arctan2(z[1],s[1])),0]
    p0=np.r_[p0,q0]
    def state(p):
        q=p[nh:].reshape(N,6)
        X0=[];V0=[]
        for b,ax,u in zip(B,AX,q):
            j=clips.index(b['clip']);sh=np.r_[p[3+2*j:5+2*j],0]
            X0.append(np.r_[b['pose'],0.]+sh+u[0]*ax[0]+u[1]*ax[1]+u[2]*ax[2]);V0.append(sv.launch_velocity(*u[3:],ax))
        return q,np.array(X0),np.array(V0)
    def errs(p,full=False,TT=None):
        q,X0,V0=state(p);tt,xs,_=sv.fly(X0,V0,TT or T,p[0]*1e-3,p[1]*1e-3,h=H,g=386.1*p[2]);o=[]
        for i,b in enumerate(B):
            m=slice(None) if full else sel[i]
            # cubic enough: 120 Hz steps, linear between them errs < 0.01 in
            X=np.c_[[np.interp(tm[i][m],tt,xs[:,i,j]) for j in range(3)]].T;o.append((X,sv.project(X,b['cam'])-b['px'][m]))
        return o
    def res(p):
        q=p[nh:].reshape(N,6);o=[(e/3).ravel() for _,e in errs(p)]
        o.append(np.c_[q[:,1]/1.0,q[:,5]/3].ravel());o.append(p[3:nh]/psd)
        o.append([(p[0]-(1.9 if kd is None else kd*1e3))/(3 if kd is None else 1e-5),(p[1]-kl*1e3)/(1.5 if spin else 1e-6),(p[2]-1)/(.3 if free_g else 1e-6)]);return np.concatenate(o)
    n=[2*int(s.sum()) for s in sel];tot=sum(n)+2*N+(nh-3)+3;S=np.zeros((tot,len(p0)),int);S[:sum(n),:3]=1;row=np.cumsum([0]+n)
    for i,b in enumerate(B):
        j=clips.index(b['clip']);S[row[i]:row[i+1],3+2*j:5+2*j]=1;S[row[i]:row[i+1],nh+6*i:nh+6*i+6]=1;S[sum(n)+2*i:sum(n)+2*i+2,nh+6*i:nh+6*i+6]=1
    a=sum(n)+2*N
    for j in range(nh-3):S[a+j,3+j]=1
    S[-3:,:3]=np.eye(3,dtype=int)
    r=least_squares(res,p0,loss='soft_l1',x_scale='jac',jac_sparsity=S,max_nfev=60,bounds=(np.r_[-.01,-4,.5,np.full(len(p0)-3,-np.inf)],np.r_[8,4,1.6,np.full(len(p0)-3,np.inf)]));p=r.x
    J=r.jac.toarray() if hasattr(r.jac,'toarray') else r.jac;sd=np.sqrt(np.diag(np.linalg.pinv(J.T@J)))
    q,X0,V0=state(p);full=errs(p,True,max(t[-1] for t in tm)+2*H)
    out=dict(kd=p[0]*1e-3,kd_sd=sd[0]*1e-3,kl=p[1]*1e-3,kl_sd=sd[1]*1e-3,g=386.1*p[2],g_sd=386*sd[2],shift=p[3:nh].reshape(-1,2),X0=X0,V0=V0,launch=q,axes=AX,cost=r.cost,
             rms=[float(np.sqrt((e**2).sum(1).mean())) for _,e in errs(p)],full=full,sel=sel,clips=clips)
    return out
def show(f,B,lab):
    print(lab,'cost %.0f kd %.2fe-3 +-%.2f kl %.2fe-3 +-%.2f g %.0f+-%.0f shift'%(f['cost'],f['kd']*1e3,f['kd_sd']*1e3,f['kl']*1e3,f['kl_sd']*1e3,f['g'],f['g_sd']),f['shift'].round(1).tolist());print('   rms px',np.round(f['rms'],1).tolist())
