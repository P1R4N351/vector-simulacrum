"""Screen decoded physical XYZ words in received slot order without clock interpolation."""
import csv
import gzip
import io
from pathlib import Path
import subprocess
import numpy as np
import matplotlib.pyplot as plt

here=Path(__file__).resolve().parent
root=here.parents[2]
def git(*args):
    return subprocess.check_output(["git",*args],cwd=root)
files=git("ls-files","evidence/*/cube.csv.gz").decode().splitlines()
files+=["evidence/unit3-cube-accelerometer/"+f+".csv" for f in ("resting","undock-check","pickup")]
files += ["evidence/unit3-docked-grip/cube.csv","evidence/unit3-wheelstand/docked-cube-lights/cube.csv"]
runs=[]
sensitivity=[]
events=[]
for path in sorted(files):
    raw=git("show","HEAD:"+path)
    if path.endswith(".gz"): raw=gzip.decompress(raw)
    grouped={}
    for row in csv.DictReader(io.StringIO(raw.decode())):
        if "x0" in row:
            grouped.setdefault("",[]).extend([dict(sec=row["sec"],slot=i,**{a:row[a+str(i)] for a in "xyz"}) for i in range(3)])
            continue
        grouped.setdefault(row.get("trial",""),[]).append(row)
    for trial,rows in grouped.items():
        r=rows[0]
        axes="xyz" if "x" in r else ["x_counts","y_counts","z_counts"]
        slot=next(k for k in ("slot","sample","index_in_packet") if k in r)
        clock=next(k for k in ("sec","packet_receipt_s","receipt_s","packet_s","robot_rx_uptime_s") if k in r)
        label=path.split("evidence/")[1].replace("/cube.csv.gz","").replace(".csv","") + (" "+trial if trial else "")
        slots=np.array([int(r[slot]) for r in rows])
        assert np.array_equal(slots,np.arange(len(rows))%3),label
        t=np.array([float(r[clock]) for r in rows])
        assert np.all(np.diff(t)>=0),label
        magnitude=np.linalg.norm(np.array([[int(r[a]) for a in axes] for r in rows])/8192,axis=1)
        for limit in (.05,.10,.20):
            spans=np.flatnonzero(np.diff(np.r_[False,magnitude<limit,False])).reshape(-1,2)
            for i,j in spans:
                if j-i>=2 and j+3<=len(rows) and max(magnitude[j:j+3])>1.5:
                    sensitivity.append([label,t[i],limit,j-i,max(magnitude[j:j+3])])
        low=magnitude<.05
        bounds=np.flatnonzero(np.diff(np.r_[False,low,False])).reshape(-1,2)
        count=0
        for i,j in bounds:
            if j+3>len(rows): continue
            peak=max(magnitude[j:j+3])
            if peak<=1.5: continue
            events.append([label,i,int(slots[i]),t[i],j-i,min(magnitude[i:j]),peak])
            count+=int(j-i>=2)
        runs.append([label,len(rows),int(low.sum()),count])
for name,header,data in [("sensitivity","recording first_receipt_s cutoff_g low_slots peak_next_three_g",sensitivity),("runs","recording slots low_slots qualifying_events",runs),("events","recording first_index first_slot first_receipt_s low_slots minimum_g peak_next_three_g",events)]:
    with (here/(name+".csv")).open("w") as f:
        w=csv.writer(f,lineterminator="\n");w.writerow(header.split());w.writerows(data)
print(len(runs),sum(r[1] for r in runs),"streams/slots")
print(*events,sep="\n")
fig,ax=plt.subplots(figsize=(9,4),layout="constrained")
for e in events:
    ax.scatter(e[4],e[6],s=35,color="#1677a0")
    if e[4]>=2: ax.annotate(e[0].split("/")[-1],(e[4],e[6]),xytext=(5,4),textcoords="offset points")
ax.set(xlabel="Consecutive received slots below 0.05 g",ylabel="Peak over next three slots (g)")
ax.set_xticks(range(1,1+max(e[4] for e in events)))
fig.savefig(here/"events.png",dpi=150)
