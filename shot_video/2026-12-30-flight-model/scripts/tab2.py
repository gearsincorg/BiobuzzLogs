import re,sys
s=open('tab.py').read().split('m=sys.argv[1]')[0];exec(s)
tx=open('C:/GitHub/FtcRobotController/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/ShooterSubsystem.java',encoding='utf-8').read()
t=np.array([[float(x) for x in r] for r in re.findall(r'\{ +([\d.]+), +([\d.]+), +([\d.]+), +([\d.]+) \}',tx[tx.index('SHOT_TABLE_V1 ='):tx.index('SHOT_TABLE_V2 =')])])
def ent(v):return np.degrees(np.arctan2(v[:,2],np.hypot(v[:,0],v[:,1])))
S=np.linspace(4,8.5,451)
def ev(kd,kl,s,a,d):
    h,tt,v=hts(kd,kl,[s,s*1.01,s*.99,s,s],[a,a,a,a+1,a-1],d);return h[0],(h[1]-h[2])/2,(h[3]-h[4])/2,ent(v)[0],tt[0]
def tol(kd,kl,s,a,d):
    h=np.nan_to_num(hts(kd,kl,S,np.full(len(S),a),d)[0],nan=-9);g=S[(h>=LO)&(h<=HI)];A=np.arange(a-12,a+12.01,.25);q=np.nan_to_num(hts(kd,kl,np.full(len(A),s),A,d)[0],nan=-9);b=(q>=LO)&(q<=HI);i=len(A)//2;l=u=i
    if not b[i] or not len(g):return 'out'
    while l>0 and b[l-1]:l-=1
    while u<len(A)-1 and b[u+1]:u+=1
    return 'speed %+.1f/%+.1f%% angle %+.1f/%+.1f'%(100*(g.min()/s-1),100*(g.max()/s-1),A[l]-a,A[u]-a)
for kd,kl,n in((KD,KL,'best'),(1.71e-3,0,'dragonly')):
    print(n,'hood 65')
    for d in(48,54,60,66,70,78,84,90,96):
        o=[]
        for z in(57,59,61):
            h,tt,v=hts(kd,kl,S,np.full(len(S),58.1),d);i=int(np.argmax(np.nan_to_num(h,nan=-9)>=z));o.append(S[i])
        s=o[1];e=ev(kd,kl,s,58.1,d);w=s/.408
        print('%d wheel %s  V %.1f entry %.0f tof %.2f'%(d,[round(x/.408,1) for x in o],1.7+.002*w/(np.pi*.072)*60,e[3],e[4]),tol(kd,kl,s,58.1,d))
    print(n,'hood free: V1 flights on V2, and the most tolerant angle with entry <= -25')
    for d in(24,30,36,42,48,54,60,66,72,78,84,90,96):
        w1,hd=[np.interp(d,t[:,0],t[:,j]) for j in(1,2)];s,a=w1*.476,hd-4.9;e=ev(kd,kl,s,a,d)
        best=None
        for a2 in np.arange(58.,84,1):
            h,tt,v=hts(kd,kl,S,np.full(len(S),a2),d);h=np.nan_to_num(h,nan=-9);k=(h>=LO)&(h<=HI)
            if not k.any():continue
            i=int(np.argmax(h>=59));f=ev(kd,kl,S[i],a2,d)
            if f[3]>-25:continue
            miss=np.hypot(3*f[1],3*f[2])
            if best is None or miss<best[0]-.05:best=(miss,a2,S[i],f)
        r='V1 flight: V2 wheel %.1f hood %.0f z %.0f entry %.0f'%(s/.408,a+6.9,e[0],e[3])
        if best:m,a2,s2,f=best;w=s2/.408;r+=' | opt hood %.0f wheel %.1f V %.1f entry %.0f tof %.2f miss1sd %.1f in %s'%(a2+6.9,w,1.7+.002*w/(np.pi*.072)*60,f[3],f[4],m,tol(kd,kl,s2,a2,d))
        print(d,r)
