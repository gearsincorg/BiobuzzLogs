from joint import *
B=load();m=sys.argv[1]
def kw(name,f=None):return {'none':dict(kd=1e-9),'drag':{},'lift':dict(spin=True)}[name]
def depth(b,X):return ((X-b['cam']['pos'])@sv.rmat(b['cam']['rot']).T)[:,2]
def land(f,b,i):
    tt,xs,vs=sv.fly(f['X0'][i:i+1],f['V0'][i:i+1],1.7,f['kd'],f['kl'],h=1/240);x=xs[:,0];k=x[:,2].argmax();j=k+np.argmax(x[k:,2]<=1.45);return x[j],tt[j]
if m=='all':
    for n in('none','drag','lift'):
        f=fit(B,**kw(n));show(f,B,n)
        X,t=land(f,B[14],14);print('   clip3 ball3 lands at',X.round(1),'t %.3f'%t,'seen at (9,82)-(7,85), t %.3f'%((431-154)/240))
        if n=='lift':
            json.dump(dict(kd=f['kd'],kl=f['kl']),open('out/m.json','w'))
            for i,b in enumerate(B):
                a=sv.at_release(f,i,20.);print('   clip',b['clip'],'z20 %.2f m/s %.1f deg'%(a[0]*.0254,a[1]),'z16 %.2f m/s %.1f'%tuple(np.array(sv.at_release(f,i,16.)[:2])*[.0254,1]))
if m=='per':
    for c in range(5):
        b=[x for x in B if x['clip']==c];show(fit(b,spin=True,psd=1.5),b,'clip %d alone, lift'%c)
if m[0]=='h':
    c=int(m[1]);tr=[x for x in B if x['clip']!=c];te=[x for x in B if x['clip']==c]
    for n in('none','drag','lift'):
        f=fit(tr,**kw(n));g=fit(te,kd=max(f['kd'],1e-9),kl=f['kl'],cut=.28,psd=1.5);E=[]
        for i,b in enumerate(te):
            X,e=g['full'][i];inch=e*(depth(b,X)/b['cam']['f'])[:,None];late=b['t']-b['t'][0]>.28
            E.append((np.hypot(*inch[-3:].mean(0)),inch[-3:].mean(0)[1],b['t'][-1]-b['t'][0]))
        print('holdout clip',c,n,'kd %.2f kl %.2f'%(f['kd']*1e3,f['kl']*1e3),'end error in (total, down+, flight s):',[tuple(np.round(e,2)) for e in E])
        if c==3:
            X,t=land(g,te[2],2);print('    predicted landing',X.round(1),'t %.3f'%t,'seen (9,82), t 1.150')
