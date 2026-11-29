"""Transfer a start-height-only model to later, measured-start boundary probes."""
from pathlib import Path
import csv
from statistics import mean, median
import numpy as np
import matplotlib.pyplot as plt

base=Path(__file__).resolve().parent
def read(path):
    with path.open() as f:
        return list(csv.DictReader(f))

def samples(session):
    rows=read(base.parent/session/'sdk.csv')
    out=[]
    previous=''
    for i,r in enumerate(rows):
        if r['event']!='command':
            continue
        preceding=previous
        previous=r['target']
        if not (preceding=='64' and previous=='52' and float(r['duration_s'])==.45):
            continue
        before=next(s for s in reversed(rows[:i]) if s['event']=='state')
        done=next(j for j in range(i+1,len(rows)) if rows[j]['event']=='done')
        end=float(rows[done]['relative_s'])+.25
        # Same post-return measurement window for all four sessions.
        after=next(s for s in reversed(rows[done+1:]) if s['event']=='state' and float(s['relative_s'])<=end)
        assert after['in_position']=='1' and before['in_position']=='1'
        out.append((session,float(before['lift_mm']),float(after['lift_mm']),float(after['relative_s'])))
    return out

train=sum((samples(s) for s in ('pace-repeat','reissue','near-targets')),[])
test=samples('target-boundary')
assert len(train)==20 and len(test)==8
x=np.array([r[1] for r in train]); y=np.array([r[2] for r in train])
slope,intercept=np.polyfit(x,y,1)
sim={float(r['s']):float(r['lift_mm']) for r in read(base/'replay.csv')}
markers=[r for r in read(base/'sdk.csv') if r['event']=='probe']
data=[]
for i,((_,start,actual,t),m) in enumerate(zip(test,markers,strict=True)):
    target=float(m['target'])
    data.append([i+1,start,actual,target,sim[t],median(y),start*slope+intercept])
with (base/'start-height.csv').open('w') as f:
    w=csv.writer(f,lineterminator='\n')
    w.writerow('trial start_mm measured_mm probe_target_mm canonical_mm training_median_mm regression_mm'.split())
    w.writerows(data)
a=np.array(data)
flags=read(base/'boundary.csv')
observed=np.array([int(r['physical_moved']) for r in flags],dtype=bool)
print('training range',min(x),max(x),'unique',len(set(x.round(3))),'slope',slope,'intercept',intercept,'median',median(y),'held starts',min(a[:,1]),max(a[:,1]))
for k in (4,5,6):
    print(k,'mean absolute error',mean(abs(a[:,k]-a[:,2])),'correct moves',sum((abs(a[:,k]-a[:,3])>=5)==observed))
fig,(ax,bx)=plt.subplots(1,2,figsize=(10,4),layout='constrained')
ax.scatter(x,y,label='Earlier recordings',alpha=.5)
ax.scatter(a[:,1],a[:,2],marker='x',color='black',label='Held out')
grid=np.linspace(min(x),max(x))
ax.plot(grid,grid*slope+intercept,label='Earlier fit')
ax.set(xlabel='Height before lowering (mm)',ylabel='Settled height (mm)')
for k,label in [(2,'Measured'),(4,'Canonical'),(5,'Earlier median'),(6,'Earlier fit')]:
    bx.plot(a[:,0],a[:,k],'.-',label=label)
bx.set(xlabel='Held-out trial',ylabel='Settled height (mm)')
for panel in (ax,bx):panel.legend(fontsize=8)
fig.savefig(base/'start-height.png',dpi=150)
