"""Select reflected lift inertia on earlier sessions; score that choice on an independent run."""
import csv
from concurrent.futures import ThreadPoolExecutor
from math import sqrt
import os
from pathlib import Path
from statistics import mean
import subprocess
from tempfile import TemporaryDirectory

base=Path(__file__).resolve().parent
root=base.parent
runner=root.parent/"workshop-joints-20261127/lift-duration/replay.mjs"
def read(path):
    with path.open() as f:
        return list(csv.DictReader(f))

def replay(case):
    session, factor=case
    rows=read(root/session/"sdk.csv")
    with TemporaryDirectory() as tmp:
        src=Path(tmp)
        dst=src/"output"
        dst.mkdir()
        with (src/"recording.csv").open("w") as f:
            w=csv.writer(f,lineterminator="\n")
            w.writerow("s event target_mm duration_s lift_mm head_deg gyro left right dock reserved in_position".split())
            for r in rows:
                w.writerow([r["relative_s"],r["event"],r["target"],.6,r["lift_mm"],r["head_deg"],r["gy"],r["left"],r["right"],r["dock"],"",r["in_position"]])
        env=dict(os.environ,VECTOR_LIFT_ARMATURE_KGM2=str(5e-6*factor),VECTOR_REPLAY_OUTPUT=dst.as_uri()+"/")
        subprocess.run(["node",runner,src.as_uri()+"/"],check=True,env=env)
        sim=read(dst/"replay.csv")
        returns=read(dst/"returns.csv")
    states=[r for r in rows if r["event"]=="state"]
    cmd=[r for r in rows if r["event"]=="command"]
    done=[r for r in rows if r["event"]=="done"]
    assert len(sim)==len(states) and len(returns)==len(cmd)
    assert all(float(a["s"])==float(b["relative_s"]) for a,b in zip(sim,states))
    if factor==1:
        archived=read(root/session/"replay.csv")
        assert sim==archived
    output=[]
    for i,(c,d) in enumerate(zip(cmd,done)):
        start=float(c["relative_s"])
        stop=float(d["relative_s"])
        nxt=float(cmd[i+1]["relative_s"]) if i+1<len(cmd) else float(sim[-1]["s"])+.01
        target=int(c["target"])
        ids=[j for j,s in enumerate(sim) if start<=float(s["s"])<nxt]
        active=[j for j in ids if float(sim[j]["s"])<=stop]
        err=sqrt(mean((float(states[j]["lift_mm"])-float(sim[j]["lift_mm"]))**2 for j in active))
        def endpoints(samples):
            off=next(j for j in ids if samples[j]["in_position"]=="0")
            ready=next((j for j in ids if j>off and samples[j]["in_position"]=="1"),None)
            if ready is None: return "", ""
            h=[float(samples[j]["lift_mm"]) for j in range(off,ready+1)]
            return float(sim[ready]["s"])-start,(h[-1]-min(h) if target==52 else max(h)-h[-1])
        output.append([session,factor,i+1,target,err,*endpoints(states),*endpoints(sim),returns[i]["result"]])
    return output

if __name__=="__main__":
    with ThreadPoolExecutor(max_workers=2) as ex:
        training=sum(ex.map(replay,[(s,m) for m in (1,0,4,16,64,256) for s in ("recovery","recovery-repeat")]),[])
        factors=sorted({r[1] for r in training})
        best=min(factors,key=lambda m:mean(r[4] for r in training if r[1]==m))
        print("selected",best,"training scores",[(m,mean(r[4] for r in training if r[1]==m)) for m in factors],flush=True)
        test=sum(ex.map(replay,[("hold-crossover",m) for m in sorted({1,best})]),[])
    with (base/"scores.csv").open("w") as f:
        w=csv.writer(f,lineterminator="\n")
        w.writerow("session inertia_factor move target_mm trajectory_rmse_mm physical_ready_s physical_recovery_mm sim_ready_s sim_recovery_mm action_result".split())
        w.writerows(training+test)
