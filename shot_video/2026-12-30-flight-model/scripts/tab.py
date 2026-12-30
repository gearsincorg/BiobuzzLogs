import sys;sys.path.insert(0,'C:/GitHub/FtcRobotController/tools')
import shotvideo as sv,numpy as np,re
import json;M=json.load(open('out/m.json'))
KD,KL=M['kd'],M['kl'];LO,HI=54.4,63.
def hts(kd,kl,sp,an,dist):
    m=dict(kd=kd,kl=kl,release_x=2.,release_z=16.);r=sv.height_at(m,np.asarray(sp)/.0254,np.asarray(an),dist-4);return r[0],r[1],r[2]
def table(kd,kl,label,k2=.408,o2=-6.9):
    print('\n##',label);S=np.linspace(4,8.5,181);out={}
    AN=np.arange(56,84,1.);Z=np.random.default_rng(1).normal(size=(400,2))
    print('dist | hood65: wheel V  spd-window  ang-window  P(in) | free: hood wheel V spd-win ang-win P tof entry')
    for d in(24,30,36,42,48,54,60,66,70,78,84,90,96):
        A,Sg=np.meshgrid(AN,S);h,t,v=hts(kd,kl,Sg.ravel(),A.ravel(),d);h=np.nan_to_num(h,nan=-99.).reshape(A.shape)
        ok=(h>=LO)&(h<=HI)
        from scipy.ndimage import map_coordinates
        def P(a,s):
            q=map_coordinates(h,[(s*(1+.03*Z[:,0])-4)/.025,(a+3*Z[:,1])-56],order=1,mode='nearest');return ((q>=LO)&(q<=HI)).mean()
        def win(a,s):
            j=int(round(a-56));c=S[ok[:,j]];sw=(c.min()/s-1,c.max()/s-1) if len(c) else (0,0)
            aa=np.arange(56,83.01,.25);q=map_coordinates(h,[np.full(len(aa),(s-4)/.025),aa-56],order=1);g=(q>=LO)&(q<=HI);i=np.argmin(abs(aa-a));
            if not g[i]:return sw,(0,0)
            l=i
            while l>0 and g[l-1]:l-=1
            u=i
            while u<len(aa)-1 and g[u+1]:u+=1
            return sw,(aa[l]-a,aa[u]-a)
        def best(a):
            c=S[ok[:,int(round(a-56))]]
            if not len(c):return None
            p=[P(a,s) for s in c];i=int(np.argmax(np.convolve(p,np.ones(3)/3,'same')));return c[i],p[i]
        row='%3d |'%d
        def fmt(a):
            b=best(a)
            if not b:return 'none'
            s,p=b;w=s/k2;rpm=w/(np.pi*.072)*60;sw,aw=win(a,s);hh,tt,vv=hts(kd,kl,[s],[a],d);en=np.degrees(np.arctan2(vv[0][2],np.hypot(*vv[0][:2])))
            return 'hood %.0f ball %.2f wheel %.1f %.1fV spd %+.0f..%+.0f%% ang %+.1f..%+.1f P %.2f tof %.2f entry %.0f h %.0f'%(a-o2,s,w,1.7+.002*rpm,100*sw[0],100*sw[1],*aw,p,tt[0],en,hh[0])
        c=[(best(a)[1] if best(a) else 0) for a in np.arange(58,84,1.)]
        # flattest angle within .02 of the best chance (least wheel speed, least battery)
        k=[i for i,x in enumerate(c) if x>=max(c)-.02][0]
        print(row,fmt(58.),'\n    |',fmt(58.+k));
    return
def v1(kd,kl,label):
    tx=open('C:/GitHub/FtcRobotController/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/ShooterSubsystem.java',encoding='utf-8').read()
    t=np.array([[float(x) for x in r] for r in re.findall(r'\{ +([\d.]+), +([\d.]+), +([\d.]+), +([\d.]+) \}',tx[tx.index('SHOT_TABLE_V1 ='):tx.index('SHOT_TABLE_V2 =')])])
    print('\nV1 table through',label);
    for d in(24,36,48,60,70,78,84,96):
        w,hd,tf=[np.interp(d,t[:,0],t[:,j]) for j in(1,2,3)];h,tt,v=hts(kd,kl,[w*.476],[hd-4.9],d)
        print(d,'wheel %.2f hood %.1f -> ball %.2f launch %.1f height at lip %.1f tof %.2f'%(w,hd,w*.476,hd-4.9,h[0],tt[0]))
m=sys.argv[1]
if m=='a':table(KD,KL,'best fit');v1(KD,KL,'best fit')
if m=='b':table(1.71e-3,0,'drag only');v1(1.71e-3,0,'drag only')
