import cv2,sys,numpy as np
S=sys.argv[1]
for n,f in enumerate(('IMG_6890','IMG_6891')):
    c=cv2.VideoCapture(f'C:/PerfLogs/{f}.MOV'); F=[]
    while True:
        ok,im=c.read()
        if not ok: break
        F.append(im)
    F=np.array(F); np.save(f'{S}/v/f{n}.npy',F)
    med=np.median(F[::8],axis=0).astype(np.uint8); cv2.imwrite(f'{S}/v/med{n}.png',med)
    big=cv2.resize(med,None,fx=2,fy=2,interpolation=cv2.INTER_CUBIC)
    for i in range(0,2560,160): cv2.line(big,(i,0),(i,1440),(255,255,0),1); cv2.putText(big,str(i//2),(i+2,14),0,.5,(0,255,255),1)
    for j in range(0,1440,160): cv2.line(big,(0,j),(2560,j),(255,255,0),1); cv2.putText(big,str(j//2),(2,j+14),0,.5,(0,255,255),1)
    cv2.imwrite(f'{S}/v/L{n}.png',big[:,:1300]); cv2.imwrite(f'{S}/v/R{n}.png',big[:,1100:2560])
    # camera shake: phase correlation first vs others
    g=[cv2.cvtColor(F[k],cv2.COLOR_BGR2GRAY).astype(np.float32) for k in range(0,len(F),40)]
    print(f,[tuple(round(v,2) for v in cv2.phaseCorrelate(g[0],x)[0]) for x in g[1:]])
