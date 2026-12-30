import sys;sys.path.insert(0,'C:/GitHub/FtcRobotController/tools')
import cv2,numpy as np,shotvideo as sv
F=np.load('out/F.npy',mmap_mode='r');med=cv2.imread('out/med.png');D=[]
for k in range(len(F)):
    im=np.array(F[k]);x=cv2.absdiff(im,med).max(2);h=cv2.cvtColor(im,cv2.COLOR_BGR2HSV)
    m=((x>25)&(h[...,0]>12)&(h[...,0]<40)&(h[...,1]>75)&(h[...,2]>80)).astype(np.uint8)
    m[455:,1000:]=0;m=cv2.morphologyEx(m,cv2.MORPH_CLOSE,np.ones((3,3),np.uint8))
    N,_,st,ce=cv2.connectedComponentsWithStats(m)
    for i in range(1,N):
        if st[i,4]>=40:D.append((k,*ce[i],st[i,4],st[i,2],st[i,3],st[i,1]))
D=np.array(D);tr=[]
for k in range(len(F)):
    d=D[D[:,0]==k];c=[]
    for i,t in enumerate(tr):
        g=k-t[-1][0]
        if g>12:continue
        q=np.array(t[-10:])
        if len(q)>=4:pr=[np.polyval(np.polyfit(q[:,0]-k,q[:,j],2 if len(q)>=9 else 1),0) for j in(1,2)];lim=8+g
        else:
            if g>3:continue
            pr=q[-1,1:3];lim=18*g
        for j,o in enumerate(d):
            e=np.hypot(o[1]-pr[0],o[2]-pr[1])
            if e<lim:c.append((e,i,j))
    ui=set();uj=set()
    for e,i,j in sorted(c):
        if i in ui or j in uj:continue
        ui.add(i);uj.add(j);tr[i].append(d[j])
    tr+=[[o] for j,o in enumerate(d) if j not in uj]
tr=[np.array(t) for t in tr if len(t)>=10 and np.ptp(np.array(t)[:,1:3],axis=0).max()>40]
np.save('out/tr.npy',np.array(tr,dtype=object),allow_pickle=True)
im=med.copy()
for n,t in enumerate(tr):
    col=[(0,0,255),(0,255,0),(255,0,0),(0,255,255),(255,0,255),(255,255,0)][n%6]
    for o in t:cv2.circle(im,(int(o[1]),int(o[2])),2,col,-1)
    cv2.putText(im,str(n),(int(t[0,1])+5,int(t[0,2])),0,.6,col,2)
    print(n,'frames %d-%d n%d (%.0f,%.0f)->(%.0f,%.0f) top y %.0f@%d'%(t[0,0],t[-1,0],len(t),*t[0,1:3],*t[-1,1:3],t[:,2].min(),t[t[:,2].argmin(),0]),'size first %s mid %s'%(t[:6,4:6].max(1).tolist(),np.median(t[len(t)//2-3:len(t)//2+3,4:6],0)))
cv2.imwrite('out/tracks.png',im)
# LED colour through the clip
last=None
for k in range(len(F)):
    p=np.array(F[k][505:535,1095:1120]).reshape(-1,3).mean(0);b=np.array(F[k][500:545,1080:1140]).reshape(-1,3).mean(0)
    c='BGR'[int(b.argmax())]
    if c!=last:print('LED',k,c,b.round());last=c
# frozen/duplicate frames?
s=[float(np.abs(F[k+1][::4,::4].astype(int)-F[k][::4,::4]).mean()) for k in range(len(F)-1)];print('dup frames',sum(x<.02 for x in s),np.round(np.percentile(s,[0,5,50,95]),2))
