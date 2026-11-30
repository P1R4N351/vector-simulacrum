"""Isolate the vertical wrist estimate with the baseline horizontal velocity fixed."""
import csv
import gzip
import os
import subprocess
import tempfile
import numpy as np
from pathlib import Path
from replay import here, captures

with (here/"wrist.csv").open() as f:
    cases = list(csv.DictReader(f))
with (here/"wrist-replay.csv").open("w") as out, tempfile.TemporaryDirectory() as tmp:
    writer = csv.writer(out, lineterminator="\n")
    writer.writerow(["run","pivot","initial_vz_mm_s","phase_ms","low_pair","impact_xyz_rmse_g"])
    for run, (folder,stamp) in captures.items():
        slot = 1 if run=="shelf" else 0
        with gzip.open(here/folder/"cube.csv.gz","rt") as f:
            rows = list(csv.DictReader(f))
        index = next(i for i,r in enumerate(rows) if float(r["sec"])==stamp and int(r["slot"])==slot)
        def xyz(rows):
            return np.array([[float(r[k]) for k in "xyz"] for r in rows])/8192
        obs = xyz(rows[index:index+5])
        for pivot,vz in [("stationary",0),*((r["pivot"],float(r["wrist_up_mm_s"])) for r in cases if r["run"]==run)]:
            path=Path(tmp)/"packets.csv"
            env=dict(os.environ,VECTOR_PACKET_CSV=str(path),VECTOR_RELEASE_VERTICAL_MMPS=str(vz))
            subprocess.run(["node","browser_impact_slip.mjs",run,"--rotation-sweep","--camera-midpoint"],
                           cwd=here.parent,env=env,check=True)
            if pivot=="stationary":
                with gzip.open(here.parent/f"release-pitch/{run}-mid.csv.gz","rb") as f:
                    assert f.read()==path.read_bytes()
            with path.open() as f:
                packets=list(csv.DictReader(f))
            for phase in range(0,30,5):
                data=xyz([r for r in packets if int(r["phase_ms"])==phase])
                candidates=[data[i:i+5] for i in range(slot,len(data)-4,3)
                            if np.max(np.linalg.norm(data[i:i+2],axis=1))<.05]
                assert len(candidates)<=1
                err=np.sqrt(np.mean((candidates[0][2:]-obs[2:])**2)) if candidates else ""
                writer.writerow([run,pivot,vz,phase,int(bool(candidates)),err])
