import numpy as np,sys
from lm import *; import cam
S=sys.argv[1]; MODE=sys.argv[2]   # nodrag | drag | freeg
T=[np.load(f'{S}/v/tr{n}.npy',allow_pickle=True)[:4] for n in(0,1)]
pose=[(119.65,20.04),(120.55,21.38)]; goal=np.array([59.375,55.5])
# free-flight frames: from launch until just before it can touch the hive (tuned below by residual)
END=[[213,230,270,274],[172,185,287,283]]
seg=[]
for n in(0,1):
    for i,t in enumerate(T[n]):
        q=t[t[:,0]<=END[n][i]].astype(float); seg.append((n,q[:,0]/240,q[:,1:3]))
def traj(b,t,kd,g):
    # b: pos at t0 (first frame), velocity; RK-free: fine fixed step integration w/ quadratic drag
    if kd==0: return b[:3]+np.outer(t,b[3:6])+np.outer(t*t/2,[0,0,-g])
    N=max(int(t[-1]*240),1); h=t[-1]/N; x=np.array(b[:3],float); v=np.array(b[3:6],float); X=[x]
    acc=lambda v:np.array([0,0,-g])-kd*np.linalg.norm(v)*v
    for _ in range(N):
        a=acc(v); vm=v+a*h/2; x=x+vm*h; v=v+acc(vm)*h; X.append(x)
    X=np.array(X); return np.c_[[np.interp(t,np.arange(N+1)*h,X[:,j]) for j in range(3)]].T
def unpack(p): return p[:16],p[16],p[17],p[18:].reshape(8,6)
def fun(p,full=False):
    c,kd,g,B=unpack(p); o=[cam.res(c)]; px=[]
    if MODE=='nodrag': kd=0
    if MODE!='freeg': g=386.1
    for (n,t,u),b in zip(seg,B):
        X=traj(b,t-t[0],kd,g); q=cam.proj(X,c[4+6*n:10+6*n],c[0],c[1]); r=(q-u); px.append(r)
        o.append((r/1.5).ravel()/2)         # correlated samples: weight down
        # the shot leaves over the turret (loose, 2 in sideways of the turret-to-goal line at the start)
        d=(goal-pose[n])/np.linalg.norm(goal-pose[n]); s=X[0,:2]-pose[n]; o.append([(d[0]*s[1]-d[1]*s[0])/1.5]); o.append([np.degrees(np.arctan2(d[0]*b[4]-d[1]*b[3],d[0]*b[3]+d[1]*b[4]))/3.])
    o.append([kd/1e-3*0.3, 0]); 
    return (px if full else np.concatenate(o))
c=np.load(S+'/v/cam.npy'); B=[]
for (n,t,u) in seg:
    # start: intersect rays with the vertical turret-goal plane, fit parabola
    cc=c[4+6*n:10+6*n]; R=rmat(cc[:3]); d=(goal-pose[n])/np.linalg.norm(goal-pose[n]); nrm=np.array([-d[1],d[0],0])
    ray=np.c_[(u[:,0]-640)/c[0],(u[:,1]-360)/c[0],np.ones(len(u))]@R
    s=((np.r_[pose[n],0]-cc[3:6])@nrm)/(ray@nrm); X=cc[3:6]+ray*s[:,None]; tt=t-t[0]
    pf=[np.polyfit(tt,X[:,j],2) for j in range(3)]; B.append([f[2] for f in pf]+[f[1] for f in pf])
    print('plane-only: g %.0f'%(-2*pf[2][0]),end='  ')
print()
p0=np.r_[c,2e-4,386.1,np.ravel(B)]
p,r,co,sd=lm(fun,p0,it=60)
np.save(f'{S}/v/b_{MODE}.npy',p); C,kd,g,B=unpack(p); px=fun(p,True); BS=sd[18:].reshape(8,6)
print(MODE,'cost %.1f f %.0f kd %.2e(sd %.1e) g %.1f(sd %.1f) cams %s %s'%(co,C[0],kd,sd[16],g,sd[17],C[7:10].round(1),C[13:16].round(1)))
vm=lambda d,h:np.sqrt(386.1*(h+np.hypot(h,d)))
k=0 if MODE=='nodrag' else kd
for i,((n,t,u),b,e) in enumerate(zip(seg,B,px)):
    d=(goal-pose[n])/np.linalg.norm(goal-pose[n])
    tt=np.arange(0,1.3,1/960); X=traj(b,tt,k,386.1 if MODE!='freeg' else g); V=np.gradient(X,tt,axis=0)
    D=(X[:,:2]-pose[n])@d; Vh=np.hypot(V[:,0],V[:,1]); W=np.hypot(Vh,V[:,2]); a=np.argmax(X[:,2]>=20); m=X[:,2].argmax()
    de=np.degrees(np.arctan2(d[0]*b[4]-d[1]*b[3],d[0]*b[3]+d[1]*b[4]))
    dn=[j for j in range(m,len(X)-1) if X[j,2]>=53>X[j+1,2]]
    # height when at given ground distances from the turret
    hs=[np.interp(q,D,X[:,2]) for q in(55,60,65,70)]
    print(f"v{n} b{i%4+1} first f{t[0]*240:.0f} z0 {b[2]:.1f} | at z=20: v {W[a]:.1f} ang {np.degrees(np.arctan2(Vh[a],V[a,2])):.1f} vz {V[a,2]:.0f} | dir {de:+.1f} apex {X[m,2]:.1f} at {D[m]:.1f} | z at 55/60/65/70: {' '.join('%.1f'%h for h in hs)} | rms {np.sqrt((e**2).mean()):.2f} max {np.abs(e).max():.1f}")
