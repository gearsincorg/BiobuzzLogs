import numpy as np,sys
S=sys.argv[1]
for n in(0,1):
    D=np.load(f'{S}/v/det{n}.npy'); D=D[(D[:,2]<470 if n==0 else D[:,2]<460)]; tr=[]
    # drop static clutter
    for k in np.unique(D[:,0]):
        d=[o for o in D[D[:,0]==k]]
        c=[]
        for i,t in enumerate(tr):
            gap=k-t[-1][0]
            if gap>45: continue
            q=np.array(t[-14:])
            if len(q)>=4:
                deg=2 if len(q)>=10 else 1
                pr=[np.polyval(np.polyfit(q[:,0]-k,q[:,j],deg),0) for j in(1,2)]; lim=7+.6*gap
                if len(q)<10 and gap>4: continue
            else:
                pr=q[-1,1:3]; lim=16
                if gap>3: continue
            for j,o in enumerate(d):
                e=np.hypot(o[1]-pr[0],o[2]-pr[1])
                if e<lim: c.append((e,i,j))
        ui=set();uj=set()
        for e,i,j in sorted(c):
            if i in ui or j in uj: continue
            ui.add(i);uj.add(j);tr[i].append(d[j])
        for j,o in enumerate(d):
            if j not in uj: tr.append([o])
    tr=[np.array(t) for t in tr if len(t)>=12 and np.ptp(np.array(t)[:,1:3],axis=0).max()>40]
    np.save(f'{S}/v/tr{n}.npy',np.array(tr,dtype=object),allow_pickle=True)
    print('video',n)
    for t in tr: print('  frames %d-%d n %d  (%.0f,%.0f)->(%.0f,%.0f) top y %.0f @%d'%(t[0,0],t[-1,0],len(t),*t[0,1:3],*t[-1,1:3],t[:,2].min(),t[t[:,2].argmin(),0]))
