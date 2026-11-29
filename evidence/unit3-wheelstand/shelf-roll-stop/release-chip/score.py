"""Score physical packet slots and check that moving probes preserves center motion."""
import csv
import gzip
from collections import defaultdict
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

here = Path(__file__).resolve().parent
center = (0,0,0)
def point(row):
    return tuple(int(row[f"chip_{a}_mm"]) for a in "xyz")

with (here/"travel.csv").open() as stream:
    distance = defaultdict(list)
    for row in csv.DictReader(stream):
        distance[row["run"], int(row["phase_ms"])].append(float(row["horizontal_mm"]))
assert len(distance) == 12
assert all(len(v)==27 and np.ptp(v)<1e-9 for v in distance.values())
with gzip.open(here/"packets.csv.gz","rt") as stream:
    packets = defaultdict(list)
    centers = defaultdict(list)
    for row in csv.DictReader(stream):
        run,p,phase = row["run"],point(row),int(row["phase_ms"])
        packets[run,p,phase].append([int(row[a]) for a in ("slot","x","y","z")])
        if p == center:
            centers[run].append({k:v for k,v in row.items() if k not in ("run","chip_x_mm","chip_y_mm","chip_z_mm")})
assert len(packets) == 2*27*6
runs = [("shelf","../S22B/cube.csv.gz",37.020336,1), ("pickup","../../R5/cube.csv.gz",39.980848,0)]
scores = {}
waves = {}
refs = {}
follow = {}
tails = {}
for run,source,stamp,slot in runs:
    with gzip.open(here/f"../release-pitch/{run}-mid.csv.gz","rt") as stream:
        assert centers[run] == list(csv.DictReader(stream)), "center control failed"
    with gzip.open(here/source,"rt") as stream:
        obs=list(csv.DictReader(stream))
    ix=next(i for i,r in enumerate(obs) if float(r["sec"])==stamp and int(r["slot"])==slot)
    refs[run]=np.array([[int(r[a]) for a in "xyz"] for r in obs[ix:ix+5]])/8192
    tail = obs[ix+5:ix+10]
    assert [int(r["slot"]) for r in obs[ix:ix+10]] == [(slot+i)%3 for i in range(10)]
    tails[run]=np.array([[int(r[a]) for a in "xyz"] for r in tail])/8192
    for key,rows in packets.items():
        if key[0]!=run: continue
        a=np.array(rows)
        assert np.array_equal(a[:,0], np.arange(len(a))%3)
        xyz=a[:,1:]/8192
        matches=[i for i in range(slot,len(xyz)-4,3)
                 if np.linalg.norm(xyz[i:i+2],axis=1).max()<.05]
        assert len(matches)<=1
        if matches:
            i=matches[0]
            waves[key]=xyz[i:i+5]
            follow[key]=xyz[i+5:i+10]
            assert follow[key].shape==(5,3)
            scores[key]=np.sqrt(np.mean((waves[key][2:]-refs[run][2:])**2))
with (here/"scores.csv").open("w") as stream:
    w=csv.writer(stream,lineterminator="\n")
    w.writerow(("run","chip_x_mm","chip_y_mm","chip_z_mm","phase_ms","xyz_rmse_g","following_five_rmse_g"))
    for k in sorted(packets):
        later=np.sqrt(np.mean((follow[k]-tails[k[0]])**2)) if k in follow else ""
        w.writerow([k[0],*k[1],k[2],scores.get(k,""),later])

def best(run,p=None):
    keys=[k for k in scores if k[0]==run and (p is None or k[1]==p)]
    return min(keys,key=scores.get) if keys else None

# Choose site and phase exclusively on shelf impact error.
trained=best("shelf")
p=trained[1]
with (here/"../../reproduction/impact-location.csv").open() as f:
    prior=next(r for r in csv.DictReader(f) if r["run"]=="W4" and r["selected_on_W4"]=="True")
prior_point=tuple(int(prior[k+"_mm"]) for k in "xyz")
print("selected",trained)
fig,axs=plt.subplots(2,3,figsize=(10,5.8),layout="constrained",sharex=True,sharey=True)
for axrow,(run,*_) in zip(axs,runs):
    ref=refs[run]
    c=best(run,center)
    k=best(run,p)
    all_waves=np.stack([v for key,v in waves.items() if key[0]==run])
    print(run,"qualified",len(all_waves),"best",best(run),scores[best(run)],"center",c,scores[c],
          "selected site",k,scores.get(k),"frozen phase",scores.get((run,p,trained[2])),
          "center at selected best phase",scores.get((run,center,k[2])) if k else None,
          "selected at center best phase",scores.get((run,p,c[2])))
    for key in (c,k):
        if key:
            print("following five RMS",key,np.sqrt(np.mean((follow[key]-tails[run])**2)))
    prior_key=best(run,prior_point)
    print("W4-selected site",prior_point,prior_key,scores.get(prior_key),
          "W4 site at center phase",scores.get((run,prior_point,c[2])))
    print("final Z min/max",all_waves[:,-1,2].min(),all_waves[:,-1,2].max())
    raw_peak=max(np.max(np.asarray(rows)[:,3]/8192) for key,rows in packets.items() if key[0]==run)
    print("largest Z in any received slot in the full replay",raw_peak)
    for j,ax in enumerate(axrow):
        ax.fill_between(range(1,6),all_waves[:,:,j].min(0),all_waves[:,:,j].max(0),
                        color="0.88",label="Tested range")
        ax.plot(range(1,6),ref[:,j],"ko-",label="Physical")
        ax.plot(range(1,6),waves[c][:,j],"C0.--",label="Center")
        if k: ax.plot(range(1,6),waves[k][:,j],"C3.:",label="Shelf-selected site")
        ax.set_title(f"{run.capitalize()} · {'XYZ'[j]}")
        ax.set_xticks(range(1,6))
    axrow[0].set_ylabel("Acceleration (g)")
axs[0,0].legend(fontsize=7)
for ax in axs[-1]: ax.set_xlabel("Sample slot")
fig.savefig(here/"locations.png",dpi=150)

# Summarize the canonical centered sensor only. A phase selected per recording
# gives an optimistic bound on the three-slot fit under these release settings.
with (here/"center-impact.csv").open("w") as stream:
    out = csv.writer(stream, lineterminator="\n")
    out.writerow(("run","phase_ms","physical_xyz_rms_g","xyz_rmse_g"))
    for run,*_ in runs:
        key = best(run,center)
        out.writerow((run,key[2],np.sqrt(np.mean(refs[run][2:]**2)),scores[key]))

# Relax both timing constraints: compare the physical peak XYZ vector with every
# retained slot from every probe, even slots in cases that miss the low-force pair.
with (here/"nearest-peak.csv").open("w") as stream:
    out = csv.writer(stream,lineterminator="\n")
    out.writerow(("run","physical_slot_in_window","chip_x_mm","chip_y_mm","chip_z_mm","phase_ms",
                  "replay_slot_from_first_packet","physical_x_g","physical_y_g","physical_z_g",
                  "sim_x_g","sim_y_g","sim_z_g","vector_error_g"))
    for run,*_ in runs:
        slot=np.argmax(np.linalg.norm(refs[run],axis=1))
        target=refs[run][slot]
        candidates=[]
        for (name,p,phase),rows in packets.items():
            if name!=run: continue
            xyz=np.array(rows)[:,1:]/8192
            errors=np.linalg.norm(xyz-target,axis=1)
            i=int(np.argmin(errors))
            candidates.append((errors[i],p,phase,i,xyz[i]))
        err,p,phase,i,val=min(candidates,key=lambda c:c[0])
        out.writerow((run,slot+1,*p,phase,i+1,*target,*val,err))
