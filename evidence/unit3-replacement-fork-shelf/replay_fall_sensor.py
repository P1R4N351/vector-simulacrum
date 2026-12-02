"""Replay the falling bit conditional on aggregate cliff and SDK head acceleration."""
import csv
import math
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from simulacrum.hazards import Hazards
from simulacrum.params import load, values

folder = Path(__file__).resolve().parent
data = np.genfromtxt(folder/'fall-sensor-input.csv',delimiter=',',names=True)
time = data['receipt_rel_s']
xyz = np.column_stack([data['a'+k] for k in 'xyz'])
cliff = data['cliff']
observed = data['falling']
v = values(load(model='vector_2'))
dt = v['control_period_ms']/1000
fig, (acc, state) = plt.subplots(2,1,sharex=True,layout='constrained')
acc.plot(time,np.linalg.norm(xyz,axis=1),'.-',label='SDK receipts')
for key in ('fall_accel_low_mmps2','fall_accel_high_mmps2'):
    acc.axhline(v[key],color='grey',linestyle=':')
acc.set_ylabel('Head acceleration (mm/s²)')
state.step(time,observed,where='post',label='SDK falling bit')
records=[]
for mode in ['hold','linear']:
    for phase in np.arange(0,dt,.001):
        ticks=np.arange(time[0]+phase,time[-1],dt)
        index=np.searchsorted(time,ticks,side='right')-1
        samples=xyz[index] if mode=='hold' else np.column_stack([np.interp(ticks,time,col) for col in xyz.T])
        model=Hazards(v)
        falling=[]
        for i,a in zip(index,samples):
            # Only the aggregate cliff flag is observed. One active ray is sufficient for the fall rule.
            model.update([-1 if cliff[i] else 0,0,0,0],math.hypot(*a))
            falling.append(model.falling)
        edges=np.diff(np.array([False,*falling],dtype=int))
        for edge in np.flatnonzero(edges):
            records.append((mode,round(phase*1000),int(edges[edge]),ticks[edge]))
        if phase==0:
            state.step(ticks,np.array(falling,dtype=float)+(0.04 if mode=='hold' else -.04),where='post',label=mode+' replay')
state.set(xlim=(5.3,6.14),xlabel='Seconds after pickup command',ylabel='Falling flag',yticks=[0,1])
state.legend(); acc.legend()
fig.savefig(folder/'fall-sensor-replay.png',dpi=160)
with (folder/'fall-sensor-replay.csv').open('w') as handle:
    writer=csv.writer(handle,lineterminator="\n"); writer.writerow(['interpolation','tick_phase_ms','edge','receipt_relative_s']); writer.writerows(records)
print(records)
