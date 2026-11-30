"""Plot physical trials from relative-time telemetry, preserving observation gaps."""
import csv
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt

root=Path(__file__).resolve().parent
rows=list(csv.reader(open(root/'trace.csv')))
states=np.array([[float(r[0]),*map(float,r[2:])] for r in rows if r[1]=='state'])
seen=np.array([[float(r[0]),*map(float,r[2:])] for r in rows if r[1]=='seen' and r[3]=='2'])
actions=[]
for i,r in enumerate(rows):
    if r[1]=='begin' and r[2].startswith(('pickup','roll')):
        end=next((x for x in rows[i+1:] if x[1]=='end' and x[2]==r[2]),[rows[-1][0],'stop',r[2],'interrupted'])
        actions.append((r[2],float(r[0]),float(end[0]),end[3]))
fig,axes=plt.subplots(4,len(actions),figsize=(4*len(actions),9),sharex='col',sharey='row',squeeze=False)
for j,(name,a,b,code) in enumerate(actions):
    st=states[(states[:,0]>=a-.5)&(states[:,0]<=b+.5)]
    t=st[:,0]-a
    axes[0,j].plot(t,st[:,1],color='#256e85')
    axes[0,j].set_title(f'{name[:-1].capitalize()} · attempt {j+1}' + (' (stopped)' if code=='interrupted' else ''))
    cliff=(st[:,8].astype(int)&16384)!=0
    axes[0,j].fill_between(t,0,1,where=cliff,transform=axes[0,j].get_xaxis_transform(),color='#f3bd69',alpha=.35)
    for k,label in enumerate('xyz'):
        axes[1,j].plot(t,st[:,2+k],lw=.9,label=label)
    if len(seen):
        ob=seen[(seen[:,0]>=a-.5)&(seen[:,0]<=b+.5)]
        if len(ob):
            for k,label in enumerate('xyz'):
                axes[2,j].scatter(ob[:,0]-a,ob[:,3+k],s=6,label=label)
            q=ob[:,6:10]
            q=q/np.linalg.norm(q,axis=1)[:,None]
            angle=np.degrees(2*np.arccos(np.clip(np.abs(q@q[0]),0,1)))
            axes[3,j].scatter(ob[:,0]-a,angle,s=7,color="#9C472F")
    for ax in axes[:,j]:
        ax.axvline(0,color='.5',ls=':',lw=.8);ax.axvline(b-a,color='.5',ls=':',lw=.8)
    axes[3,j].set_xlabel('Seconds from command')
axes[0,0].set_ylabel('Lift encoder (mm)');axes[1,0].set_ylabel('Head gyro (rad/s)');axes[2,0].set_ylabel('Visual cube pose (mm)')
axes[3,0].set_ylabel('Cube rotation from first\nvisible pose (°)');axes[2,0].legend(ncol=3,fontsize=8);axes[1,0].legend(ncol=3,fontsize=8);fig.tight_layout();fig.savefig(root/'contact-overlay.png',dpi=160)
for name,a,b,code in actions:
    st=states[(states[:,0]>=a)&(states[:,0]<=b)]
    ob=seen[(seen[:,0]>=a)&(seen[:,0]<=b)] if len(seen) else []
    print(name,code,round(b-a,2),np.round([min(st[:,1]),max(st[:,1])],1),len(ob),set(st[:,5]))
