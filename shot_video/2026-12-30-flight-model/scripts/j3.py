from joint import *
# height of each clip-3 ball (three missed over) and all others at the lip plane and beyond, from the joint fit
B=load();f=fit(B,spin=True)
np.savez('out/joint.npz',X0=f['X0'],V0=f['V0'],kd=f['kd'],kl=f['kl'],clip=[b['clip'] for b in B],shift=f['shift'])
tt,xs,vs=sv.fly(f['X0'],f['V0'],1.6,f['kd'],f['kl'],h=1/240)
for i,b in enumerate(B):
    ax=f['axes'][i];g=AIM[b['clip']] or None
    p=np.r_[b['pose'],0]+np.r_[f['shift'][f['clips'].index(b['clip'])],0]
    d=((xs[:,i]-p)@ax[0]);z=xs[:,i,2];D=np.hypot(*(np.array([59.375,55.5])-p[:2]))
    o=[]
    for back in(-4,0,4,8,12,16):
        j=np.argmax(d>=D+back);o.append(round(z[j],1))
    print('clip',b['clip'],'D %.1f'%D,'z at D-4,0,+4,+8,+12,+16:',o)
