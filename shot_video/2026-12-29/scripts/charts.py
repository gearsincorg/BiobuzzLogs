import sys; S=sys.argv[1]; sys.argv=['x',S,'drag']
import numpy as np,csv
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
exec(open('bundle.py').read().split("c=np.load(S+'/v/cam.npy')")[0])
OUT='C:/GitHub/BiobuzzLogs/shot_video/2026-12-29/'
C=['#257de0','#f47230']; INK='#191919'; INK2='#666666'; GR='#e6e6e6'
plt.rcParams.update({'font.family':'Segoe UI','font.size':12,'text.color':INK,'axes.edgecolor':GR,'xtick.color':INK2,'ytick.color':INK2,'axes.labelcolor':INK2})
name=['Volley 1 (15:07:20)','Volley 2 (15:08:58)']; pull=[28.340,45.107]; f0=[28.225,45.190]; tgt=4648
R=[]
for f in('150720','150858'):
    r=[(float(q['t_s']),float(q['actual_rpm'])) for q in csv.DictReader(open(f'C:/GitHub/BiobuzzLogs/logs/GFORCE_Teleop_20261229-{f}.csv'))]; R.append(np.array(r))
launch=[]
for i,(n,t,u) in enumerate(seg):
    # first tracked frame, less the travel time from flywheel height (13 in) up to where it was first seen
    p=np.load(S+'/v/b_drag.npy'); b=unpack(p)[3][i]; tl=f0[n]+t[0]-max(b[2]-13,0)/b[5]
    launch.append((n,i%4,tl-pull[n],np.interp(tl,R[n][:,0],R[n][:,1])))
for l in launch: print('v%d ball %d  %.3f s after pull  %.0f rpm'%(l[0]+1,l[1]+1,l[2],l[3]))
def clean(a):
    for s in('top','right'): a.spines[s].set_visible(False)
    a.grid(color=GR,lw=1); a.set_axisbelow(True); a.tick_params(length=0)
# ---- 1 flywheel
fig,a=plt.subplots(figsize=(11.5,6.2),dpi=140); clean(a)
a.axhline(tgt,color=INK2,lw=1.5,dashes=(4,2.7)); a.text(1.815,tgt,f'target\n{tgt}',ha='left',va='center',color=INK2,fontsize=11)
a.axvline(0,color=INK2,lw=1); a.text(.008,3962,'shoot command',color=INK2,fontsize=11,va='bottom')
for n in(0,1):
    t=R[n][:,0]-pull[n]; m=(t>-.25)&(t<1.8); a.plot(t[m],R[n][m,1],color=C[n],lw=2,label=name[n],solid_joinstyle='round')
    j=np.where(m)[0][R[n][m,1].argmin()]; 
    a.annotate(f'low {R[n][j,1]:.0f}',(t[j],R[n][j,1]),(9,-9),textcoords='offset points',ha='left',va='center',fontsize=11.5)
for n,i,t,r in launch:
    a.plot(t,r,'o',ms=8.5,color=C[n],mec='white',mew=1.5,zorder=5)
    y=[4985,4915][n]; a.plot(t,y,'o',ms=15,color=C[n],zorder=5); a.text(t,y-1,str(i+1),color='white',ha='center',va='center_baseline',fontsize=11,fontweight='bold',zorder=6)
for n in(0,1): a.text(launch[4*n][2]-.03,[4985,4915][n],f'Volley {n+1} balls leave',ha='right',va='center',fontsize=11,color=INK2,bbox=dict(fc='white',ec='none',pad=1.5),zorder=4)
a.plot([],[],'o',ms=8,color=INK2,label='speed as a ball leaves')
a.set_xlim(-.25,1.8); a.set_ylim(3950,5035); a.set_yticks(range(4000,4900,200)); a.set_xlabel('Seconds after the shoot command'); a.set_ylabel('Flywheel speed (RPM)')
a.legend(loc='lower right',frameon=False,fontsize=11.5)
fig.suptitle('Volley 1\'s last ball left about 340 RPM low; volley 2 waited for the flywheel to recover',x=.065,ha='left',fontsize=15,fontweight='bold',y=.975)
fig.text(.065,.905,'70 in from the goal, hood 23.1°, 2026-12-29. Logged speed moves in 57 RPM steps; launch times are good to about 0.02 s.',color=INK2,fontsize=11)
fig.subplots_adjust(left=.065,right=.945,top=.88,bottom=.1); fig.savefig(OUT+'flywheel_two_volleys.png')
# ---- 2 trajectories
p=np.load(S+'/v/b_drag.npy'); c,kd,g,B=unpack(p)
res=[['in the hive*','in the hive*','missed: fell short','missed: passed under'],['in','in','in','in']]
fig,ax=plt.subplots(2,1,figsize=(12,12),dpi=130,sharex=True)
for n in(0,1):
    a=ax[n]; clean(a); d=(goal-np.array(pose[n]))/np.linalg.norm(goal-np.array(pose[n])); ends=[]
    a.plot([57.6,75],[53,53],color='#8a1c1c',lw=5,solid_capstyle='round',zorder=2); a.text(66.8 if n==0 else 66.3,51.3,'hive lower lip, 53 in',ha='left' if n==0 else 'center',va='top',fontsize=11,color=INK2)
    for i in range(4):
        _,t,u=seg[4*n+i]; b=B[4*n+i]; tt=np.arange(0,t[-1]-t[0]+1e-6,1/240); X=traj(b,tt,kd,386.1); D=(X[:,:2]-np.array(pose[n]))@d
        miss=res[n][i].startswith('missed')
        a.plot(D,X[:,2],color=C[n],lw=2,solid_capstyle='round',zorder=3)
        a.plot(D[-1],X[-1,2],'X' if miss else 'o',ms=11 if miss else 9.5,color=C[n],mec='white',mew=1.5,zorder=5); ends.append([X[-1,2],D[-1],i])
    lab=sorted(ends,reverse=True); ys=[e[0] for e in lab]
    ys[0]=max(ys[0],ys[0])
    for k in range(1,4): ys[k]=min(ys[k],ys[k-1]-4.6)
    sh=(sum(e[0] for e in lab)-sum(ys))/4; ys=[y+sh for y in ys]
    for y,(z,x,i) in zip(ys,lab):
        rpm=round(launch[4*n+i][3]/10)*10
        a.plot([x+1,82],[z,y],color='#b5b5b5',lw=1,zorder=1); a.text(82.7,y,f'Ball {i+1}:  {rpm:.0f} RPM',va='center',fontsize=12.5,fontweight='bold'); a.text(103,y,res[n][i],va='center',fontsize=11.5,color=INK2)
    a.set_aspect('equal'); a.set_xlim(-6,126); a.set_ylim(10,68); a.set_yticks(range(10,70,10)); a.set_xticks(range(0,81,10)); a.set_ylabel('Height above floor (in)')
    a.set_title(name[n],loc='left',fontsize=13,fontweight='bold',color=INK)
    a.plot(0,13,'s',ms=9,color=INK2); a.text(0,11.8,'flywheel',ha='center',va='top',fontsize=10.5,color=INK2)
ax[1].set_xlabel('Distance from the turret along the shot line (in)',x=.36); ax[1].tick_params(labelbottom=True); ax[0].tick_params(labelbottom=True)
fig.suptitle('The ball that left slowest passed under the hive',x=.07,ha='left',fontsize=15,fontweight='bold',y=.985)
fig.text(.07,.928,'Fitted flight paths from 240 fps video, drawn from first sight until contact with the hive or the end of the tracked flight (× = miss).\nRPM is the logged flywheel speed as each ball left. Heights are good to about 2-3 in.   *One of these two bounced back out.',color=INK2,fontsize=11,linespacing=1.4)
fig.subplots_adjust(left=.07,right=.99,top=.89,bottom=.055,hspace=.13); fig.savefig(OUT+'ball_trajectories.png')
