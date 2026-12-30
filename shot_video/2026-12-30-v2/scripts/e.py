import cv2,numpy as np
v=cv2.VideoCapture('vid/IMG_6912.MOV');n=int(v.get(7));print('frames',n,'fps',v.get(5),v.get(3),v.get(4),'rot',v.get(48))
F=[];ts=[]
while 1:
    t=v.get(0);ok,im=v.read()
    if not ok:break
    F.append(im);ts.append(v.get(0))
F=np.array(F);np.save('out/F.npy',F);d=np.diff(ts);print(F.shape,'dt ms med',np.median(d),d.min(),d.max())
med=np.median(F[::max(1,len(F)//61)],0).astype(np.uint8);cv2.imwrite('out/med.png',med)
im=med.copy()
for k in range(0,len(F),1):
    x=cv2.absdiff(F[k],med).max(2);h=cv2.cvtColor(F[k],cv2.COLOR_BGR2HSV)
    m=(x>28)&(h[...,0]>14)&(h[...,0]<38)&(h[...,1]>90)&(h[...,2]>90)
    im[m]=(255*(k/len(F)),0,255*(1-k/len(F)))
cv2.imwrite('out/tr.png',im)
