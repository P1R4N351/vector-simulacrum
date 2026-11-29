"""Capture packet output for translated probes in two fixed release replays."""
from concurrent.futures import ThreadPoolExecutor
from itertools import product
from pathlib import Path
from tempfile import TemporaryDirectory
import csv
import gzip
import os
import subprocess

here = Path(__file__).resolve().parent
points = list(product((-15,0,15), repeat=3))
def record(task):
    run, point = task
    with TemporaryDirectory() as folder:
        path = Path(folder)/"samples.csv"
        env = {**os.environ, "VECTOR_CUBE_PROBE_MM": ",".join(map(str, point)),
               "VECTOR_PACKET_CSV": str(path)}
        subprocess.run(["node", "browser_impact_slip.mjs", run, "--rotation-sweep", "--camera-midpoint"],
                       cwd=here.parent, env=env, check=True)
        with path.open() as src, Path(str(path)+".travel.csv").open() as travel:
            return run, point, list(csv.reader(src)), list(csv.reader(travel))
with ThreadPoolExecutor(max_workers=2) as pool:
    with gzip.open(here/"packets.csv.gz","wt") as packets, (here/"travel.csv").open("w") as travel:
        writers = [csv.writer(s,lineterminator="\n") for s in (packets,travel)]
        for i,(run,p,raw,dist) in enumerate(pool.map(record, product(("shelf","pickup"),points))):
            for w,table in zip(writers,(raw,dist)):
                if i==0:
                    w.writerow(["run","chip_x_mm","chip_y_mm","chip_z_mm",*table[0]])
                w.writerows([run,*p,*row] for row in table[1:])
