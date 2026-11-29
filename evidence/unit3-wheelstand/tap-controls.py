"""Compare near-command counter edges with retained Z and inspect stationary pre-command windows."""
import csv
from pathlib import Path
import sys
import numpy as np
here = Path(__file__).resolve().parent
sys.path.insert(0,str(here.parents[1]))
from simulacrum.cube import TapCounter

def samples(path):
    return np.genfromtxt(path,delimiter=',',names=True)
scores=[]
for run in ('W4','W8','W11','W12'):
    root=here/run
    with (root/'actions.csv').open() as f:
        cue=next(float(r['sec']) for r in csv.DictReader(f) if r['kind']=='begin' and r['action']=='pop_a_wheelie')
    pkt=samples(root/'cube.csv.gz').reshape(-1,3)
    assert np.all(pkt['slot']==[0,1,2])
    t=pkt['sec'][:,0]-cue
    values=np.stack([pkt[k] for k in ('x','y','z')],axis=2)
    observed=np.r_[False,np.diff(pkt['tap'][:,0])!=0]
    model=TapCounter()
    prev=int(values[0,0,2])
    model.last=prev
    predicted=[]
    for slots in values:
        start=model.count
        for z in slots[:,2].astype(int):
            for _ in range(4): model.feed(prev)
            model.feed(z)
            prev=z
        predicted.append(model.count!=start)
    # Command-aligned early response. Exclude settling/background outside this interval.
    during=(t>=0)&(t<6)
    before=(t>=-2)&(t<0)
    end_pre=0
    state=samples(root/'state.csv.gz')
    sr=state[(state['sec']>=cue-2)&(state['sec']<cue)]
    stationary=bool(len(sr)>20 and np.max(abs(sr['left'])+abs(sr['right']))==0 and
                    np.ptp(sr['head'])<.01 and np.ptp(sr['lift'])<1)
    # Use the most recent complete stationary two-second window, if available.
    for end_pre in range(0,-61,-1):
        mask=(t>=end_pre-2)&(t<end_pre)
        sub=state[(state['sec']>=cue+end_pre-2)&(state['sec']<cue+end_pre)]
        if (mask.sum()>=40 and len(sub)>25 and np.max(abs(sub['left'])+abs(sub['right']))==0
                and np.ptp(sub['head'])<.01 and np.ptp(sub['lift'])<1):
            stationary,before,sr=True,mask,sub
            break
    else:
        end_pre=0
    magnitudes=np.linalg.norm(np.diff(values[before]/8192,axis=1),axis=2)
    scores.append([run,end_pre,stationary,len(sr),sum(before),sum(observed[before]),
                   np.max(magnitudes)*1000 if magnitudes.size else '',sum(during),sum(observed[during]),sum(np.asarray(predicted)[during]),min(6,t[-1])])
with (here/'tap-controls.csv').open('w') as f:
    w=csv.writer(f,lineterminator='\n')
    w.writerow('run pre_window_end_s stationary_before robot_rows_before packets_before counter_changes_before peak_within_packet_step_mg packets_during counter_changes_during z_hold_changes_during last_observed_s_capped'.split())
    w.writerows(scores)
for row in scores:print(*row)
