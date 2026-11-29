"""Estimate one signed residual on earlier fast lowers, then score distinct physical protocols."""
import csv
from pathlib import Path
from statistics import median, mean
import matplotlib.pyplot as plt

base=Path(__file__).resolve().parent
train_sessions=['pace-repeat','reissue','near-targets']
held_sessions=['speed-crossover','target-crossover','height-crossover']
def read(path):
    with path.open() as f:
        return list(csv.DictReader(f))
def examples(session):
    rows=read(base.parent/session/'sdk.csv')
    sim={float(r['s']):float(r['lift_mm']) for r in read(base/(session+'.csv'))}
    commands=[i for i,r in enumerate(rows) if r['event']=='command']
    result=[]
    for n,(i,end) in enumerate(zip(commands,commands[1:]+[len(rows)])):
        cmd=rows[i]
        target=float(cmd['target'])
        duration=float(cmd.get('duration_s') or .6)
        if session in train_sessions and not (target==52 and duration==.45 and n>0 and rows[commands[n-1]]['target']=='64'):
            continue
        interval=rows[i+1:end]
        finish=next(float(r['relative_s']) for r in interval if r['event']=='done')
        state=next((r for r in reversed(interval) if r['event']=='state' and finish<=float(r['relative_s'])<=finish+.25),None)
        if state is None:
            print('No packet in scoring window:',session,n+1)
            continue
        assert state['in_position']=='1'
        initial=next(float(r['lift_mm']) for r in reversed(rows[:i]) if r['event']=='state')
        direction='lower' if initial>target else 'raise'
        t=float(state['relative_s'])
        result.append([session,n+1,direction,target,duration,float(state['lift_mm']),sim[t]])
    return result
train=sum((examples(s) for s in train_sessions),[])
held=sum((examples(s) for s in held_sessions),[])
assert len(train)==20 and len(held)==47
offset=median(r[5]-r[6] for r in train)
print('training offset',offset)
with (base/'scores.csv').open('w') as f:
    w=csv.writer(f,lineterminator='\n')
    w.writerow('session command direction target_mm duration_s physical_mm canonical_mm corrected_mm'.split())
    w.writerows([*r,r[6]+offset] for r in train+held)
fig,(a,b)=plt.subplots(1,2,figsize=(10,4.5),sharey=True,layout='constrained')
def score(group):
    return [mean(abs(r[5]-r[6]-corr) for r in group) for corr in (0,offset)]
for direction,ax in [('lower',a),('raise',b)]:
    groups=[[r for r in held if r[0]==s and r[2]==direction] for s in held_sessions]
    for j,label in enumerate(('Canonical','With frozen offset')):
        ax.bar([i+.38*j for i in range(3)],[score(g)[j] for g in groups],width=.38,label=label)
    ax.set_xticks([i+.19 for i in range(3)],['Speed','Target','Prep height'])
    ax.set_title(direction.capitalize()+' endpoints')
    ax.legend()
    for s,g in zip(held_sessions,groups):print(s,direction,len(g),score(g))
    all_rows=sum(groups,[])
    print('overall',direction,score(all_rows),'opposite offset',mean(abs(r[5]-r[6]+offset) for r in all_rows))
    if direction=='lower':
        for key in sorted({(r[0],r[3],r[4]) for r in all_rows}):
            g=[r for r in all_rows if (r[0],r[3],r[4])==key]
            print('subgroup',key,len(g),score(g))
a.set_ylabel('Mean absolute encoder height error (mm)')
fig.savefig(base/'transfer.png',dpi=150)
