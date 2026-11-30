import csv
from pathlib import Path
import numpy as np
root=Path(__file__).resolve().parent
rows=list(csv.reader(open(root/'trace.csv')))
def records(kind):return [v for v in rows if v[1]==kind]
with open(root/'scores.csv','w') as f:
 w=csv.writer(f,lineterminator='\n')
 w.writerow(['command','code','duration_s','lift_min_mm','lift_max_mm','carried_id_samples','samples','cube_observations','orientation_delta_deg','planar_delta_mm'])
 for a in records('begin'):
    if not a[2].startswith(('pickup','roll')):continue
    b=next((v for v in records('end') if v[2]==a[2]),[rows[-1][0],'stop',a[2],'interrupted'])
    def within(v):return float(a[0])<=float(v[0])<=float(b[0])
    states=[v for v in records('state') if within(v)]
    obs=[v for v in records('seen') if within(v) and v[3]=='2']
    lifts=[float(v[2]) for v in states]
    angle=dist=''
    if len(obs)>=2 and obs[0][11]==obs[-1][11] and obs[0][2]==obs[-1][2]:
        u,v=[np.array(x[7:11],float) for x in [obs[0],obs[-1]]]
        angle=round(np.degrees(2*np.arccos(np.clip(abs(u@v)/(np.linalg.norm(u)*np.linalg.norm(v)),0,1))),2)
        dist=round(np.linalg.norm(np.array(obs[-1][4:6],float)-np.array(obs[0][4:6],float)),2)
    w.writerow([a[2],b[3],round(float(b[0])-float(a[0]),2),round(min(lifts),2),round(max(lifts),2),sum(int(v[6])>=0 for v in states),len(states),len(obs),angle,dist])
