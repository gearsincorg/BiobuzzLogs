import cv2,sys,numpy as np
S=sys.argv[1]
def one(n):
    F=np.load(f'{S}/v/f{n}.npy',mmap_mode='r'); med=cv2.imread(f'{S}/v/med{n}.png'); out=[]
    for k in range(len(F)):
        im=np.array(F[k]); d=cv2.absdiff(im,med).max(axis=2); h=cv2.cvtColor(im,cv2.COLOR_BGR2HSV)
        m=((d>28)&(h[...,0]>14)&(h[...,0]<38)&(h[...,1]>90)&(h[...,2]>90)).astype(np.uint8)
        m[560:]=0
        m=cv2.morphologyEx(m,cv2.MORPH_CLOSE,np.ones((3,3),np.uint8))
        N,_,st,ce=cv2.connectedComponentsWithStats(m)
        for i in range(1,N):
            if st[i,4]>=25: out.append((k,ce[i][0],ce[i][1],st[i,4],st[i,2],st[i,3]))
    # LED colour
    np.save(f'{S}/v/det{n}.npy',np.array(out)); im=med.copy()
    cmap=cv2.applyColorMap(np.arange(256,dtype=np.uint8)[None],cv2.COLORMAP_JET)[0]
    for o in out: cv2.circle(im,(int(o[1]),int(o[2])),2,tuple(int(v) for v in cmap[int(o[0]*255/len(F))]),-1)
    cv2.imwrite(f'{S}/v/tr{n}.png',cv2.resize(im[:560],None,fx=1.5,fy=1.5)); print(n,len(out))
one(int(sys.argv[2]))
