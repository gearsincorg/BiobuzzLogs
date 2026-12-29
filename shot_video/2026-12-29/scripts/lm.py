import numpy as np,cv2
class Ro:
    pass
def rmat(v): return cv2.Rodrigues(np.array(v,float).reshape(3,1))[0]
def rvec(M): return cv2.Rodrigues(np.array(M,float))[0].ravel()
def lm(fun,p,it=80,rob=1.5,steps=None):
    p=np.array(p,float); lam=1e-2
    def w(r): return 1/np.sqrt(1+(r/rob)**2)      # soft-l1 style
    def cost(r): return (2*rob*rob*(np.sqrt(1+(r/rob)**2)-1)).sum()
    r=fun(p); c=cost(r)
    for _ in range(it):
        J=np.empty((len(r),len(p)))
        for j in range(len(p)):
            h=max(1e-6,1e-5*abs(p[j])); q=p.copy(); q[j]+=h; J[:,j]=(fun(q)-r)/h
        W=w(r); A=(J*W[:,None]).T@J; g=(J*W[:,None]).T@r; D=np.diag(A)+1e-12; ok=False
        for _ in range(8):
            d=np.linalg.solve(A+lam*np.diag(D),-g); q=p+d; rn=fun(q); cn=cost(rn)
            if np.isfinite(cn) and cn<c: ok=True; break
            lam*=4
        if not ok: break
        done=(c-cn)<1e-7*c; p,r,c=q,rn,cn; lam=max(lam/5,1e-9)
        if done: break
    cov=np.linalg.pinv(A)
    return p,r,c,np.sqrt(np.abs(np.diag(cov)))
