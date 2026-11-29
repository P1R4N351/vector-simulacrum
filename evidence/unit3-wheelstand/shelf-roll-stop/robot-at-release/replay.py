"""Cross both recorded lift descent rates with both recorded cube start poses."""
import csv
import gzip
import os
from pathlib import Path
import subprocess
import tempfile

here = Path(__file__).resolve().parent
captures = {"shelf": ("../S22B",37.020336), "pickup": ("../../R5",39.980848)}
def states(path):
    with gzip.open(path/"state.csv.gz","rt") as f:
        return [{k:float(v) for k,v in r.items()} for r in csv.DictReader(f)]

def last_descent(rows,t):
    # Last resolved decrease whose endpoints both precede the low-pair packet receipt.
    candidates = [(a,b) for a,b in zip(rows,rows[1:]) if t-.25<=a["sec"]<b["sec"]<=t and b["lift"]<a["lift"]]
    a,b=candidates[-1]
    return a,b,(b["lift"]-a["lift"])/(b["sec"]-a["sec"])

if __name__=="__main__":
    speeds={"zero":0.0}
    for run,(path,t) in captures.items():
        a,b,speeds[run]=last_descent(states(here/path),t)
        print(run,a["sec"],b["sec"],speeds[run],flush=True)
    with gzip.open(here/"packets.csv.gz","wt") as data, tempfile.TemporaryDirectory() as temp:
        writer=csv.writer(data,lineterminator="\n")
        for run in captures:
            for label,speed in speeds.items():
                p=Path(temp)/"packets.csv"
                env={**os.environ,"VECTOR_PACKET_CSV":str(p),"VECTOR_RELEASE_VERTICAL_MMPS":str(speed)}
                subprocess.run(["node","browser_impact_slip.mjs",run,"--rotation-sweep","--camera-midpoint"],
                               cwd=here.parent,env=env,check=True)
                if label=="zero":
                    with gzip.open(here.parent/f"release-pitch/{run}-mid.csv.gz","rb") as control:
                        assert p.read_bytes()==control.read()
                with p.open() as f:
                    rows=csv.reader(f)
                    header=next(rows)
                    if run=="shelf" and label=="zero":
                        writer.writerow(["run","speed_source","vz_mmps",*header])
                    writer.writerows([run,label,speed,*row] for row in rows)
