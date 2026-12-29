"""Which hood angles clear the hive's near lip at each speed (the hood findings in ../README.md)."""
import numpy as np
def zat(v,ang,L,kd,z0=20.,x0=2.):
    """Height (in) at ground distance L for launch angles ang (deg from vertical), from 20 in up."""
    a=np.radians(ang); vx=v*np.sin(a); vz=v*np.cos(a); x=np.zeros_like(a)+x0; z=np.zeros_like(a)+z0; h=1/960; out=np.full_like(a,np.nan)
    for _ in range(1400):
        s=np.hypot(vx,vz); ax=-kd*s*vx; az=-386.1-kd*s*vz; nx=x+vx*h; nz=z+vz*h+az*h*h/2
        c=(x<L)&(nx>=L); out[c]=(z+(nz-z)*(L-x)/(nx-x))[c]; x,z=nx,nz; vx=vx+ax*h; vz=vz+az*h
    return out
A=np.arange(5,50,.25); NEED=54.5; OFF=6.9   # lip + ball radius; balls leave this much flatter than the hood
for kd,V0,name in((1.86e-3,208.,'drag'),(0.,200.,'no drag')):
    print('==',name)
    for lab,L,rpm,hood in(('70 side (videos)',57,4648,23.1),('70 straight',66,4648,23.1),('60 straight',56,4516,20.9),('45 straight',41,4317,15.8),('30 straight',26,4118,8.5)):
        for dr in(200,0,-100,-200,-300,-400):
            z=zat(V0*(rpm+dr)/4629,A,L,kd); i=np.nanargmax(z); ok=A[z>=NEED]
            print(f"{lab:17s} {rpm+dr}: table hood -> {np.interp(hood+OFF,A,z):.1f}; best {z[i]:.1f} at hood {A[i]-OFF:.1f};",f"clears for hood {ok.min()-OFF:.0f}..{ok.max()-OFF:.0f}" if len(ok) else 'no hood clears')
