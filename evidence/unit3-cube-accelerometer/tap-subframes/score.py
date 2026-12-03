"""Replay recorded on-air Z words through the unmodified browser tap detector."""
from pathlib import Path
import csv, gzip, io, json, subprocess
import numpy as np
import matplotlib.pyplot as plt

here=Path(__file__).resolve().parent
root=here.parents[2]
def git(*args):
    return subprocess.check_output(["git",*args],cwd=root)
def content(path):
    p=root/path
    return p.read_bytes() if p.exists() else git("show","HEAD:"+path)

def matched(actual,predicted,radius):
    obs=np.repeat(np.arange(len(actual)),actual)
    pred=np.repeat(np.arange(len(predicted)),predicted)
    i=j=n=0
    while i<len(obs) and j<len(pred):
        if pred[j]<obs[i]-radius: j+=1
        elif obs[i]<pred[j]-radius: i+=1
        else:
            n+=1
            i+=1
            j+=1
    return n

files=git("ls-files","evidence/unit3-wheelstand/*/cube.csv.gz").decode().splitlines()
out=[]
for path in files:
    data=list(csv.DictReader(io.StringIO(gzip.decompress(content(path)).decode())))
    if not data: continue
    slot=np.array([int(r["slot"]) for r in data]).reshape(-1,3)
    taps=np.array([int(r["tap"]) for r in data]).reshape(-1,3)
    assert np.all(slot==[0,1,2]) and np.all(taps==taps[:,0,None])
    z=np.array([int(r["z"]) for r in data]).reshape(-1,3)
    pred=json.loads(subprocess.check_output(["node",str(here/"replay.mjs")],input=json.dumps(z.tolist()).encode()))
    # Skip ten packets (150 reconstructed chip frames), exceeding detector debounce.
    actual=(np.diff(taps[:,0])%256)[9:]
    for mode,arr in pred.items():
        estimated=np.array(arr)[10:]
        assert len(actual)==len(estimated)
        out.append([Path(path).parent.name,mode,len(actual),sum(actual),sum(estimated),
                    matched(actual,estimated,0),matched(actual,estimated,1)])
with (here/"scores.csv").open("w") as f:
    w=csv.writer(f,lineterminator="\n")
    w.writerow("run method packets observed predicted matched_exact matched_within_one_packet".split())
    w.writerows(out)
fig,ax=plt.subplots(figsize=(11,4),layout="constrained")
subset=[r for r in out if r[1]=="hold"]
x=np.arange(len(subset))
ax.bar(x-.24,[r[3] for r in subset],width=.24,label="Recorded increments",color="#444444")
for i,mode in enumerate(["hold","linear"]):
    rows=[r for r in out if r[1]==mode]
    ax.bar(x+i*.24,[r[4] for r in rows],width=.24,label=mode.capitalize()+" reconstruction")
    print(mode,np.sum([r[2:] for r in rows],axis=0))
ax.set(xticks=x,xticklabels=[r[0] for r in subset],ylabel="Counter increments",xlabel="Physical recording")
ax.legend()
fig.savefig(here/"counts.png",dpi=160)
