import numpy as np,csv,sys,cv2
S=sys.argv[1]
box=[(560,585,725,755),(500,512,812,834)]
for n,(f,t0,t1) in enumerate((('150720',28.2,29.6),('150858',45.0,46.6))):
    F=np.load(f'{S}/v/f{n}.npy',mmap_mode='r'); y0,y1,x0,x1=box[n]
    c=[]
    for k in range(len(F)):
        a=np.array(F[k][y0:y1,x0:x1]).reshape(-1,3).astype(float); m=a.max(1)>150; a=a[m] if m.any() else a
        s=a[(a.max(1)-a.min(1))>60]; c.append((s if len(s) else a).mean(0))
    c=np.array(c)
    lab=['BGR'[i] for i in c.argmax(1)]; print('video',n,[(k,a+'>'+b) for k,(a,b) in enumerate(zip(lab,lab[1:]),1) if a!=b][:20])
    for r in csv.DictReader(open(f'C:/GitHub/BiobuzzLogs/logs/GFORCE_Teleop_20261229-{f}.csv')):
        if t0<float(r['t_s'])<t1 and (n==0 and float(r['t_s'])<29.1 or n==1 and float(r['t_s'])<46.2): print('  ',r['t_s'],r['actual_rpm'],r['gate_open'],r['balls'],r['slots_raw'],r['power'],end=';')
    print()
    T=np.load(f'{S}/v/tr{n}.npy',allow_pickle=True)
    ks=[180,200,215,225,235,245,255,265,275,285,300,320] if n==0 else [150,165,175,190,205,225,250,265,280,290,305,335]
    ox,oy=((60,60) if n==0 else (150,20)); ims=[]
    for k in ks:
        im=cv2.resize(np.array(F[k][oy:oy+260,ox:ox+330]),None,fx=1.5,fy=1.5); cv2.putText(im,str(k),(6,24),0,.8,(0,0,255),2); ims.append(im)
    cv2.imwrite(f'{S}/v/hive{n}.jpg',cv2.vconcat([cv2.hconcat(ims[i:i+4]) for i in(0,4,8)]))
