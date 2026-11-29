"""Run the canonical docked lift replay on the recorded state and command clocks."""
from pathlib import Path
import csv
import sys
import subprocess
from tempfile import TemporaryDirectory

here=Path(__file__).resolve().parent
runner=here.parents[1]/"workshop-joints-20261127/lift-duration/replay.mjs"
session = Path(sys.argv[1]).resolve() if len(sys.argv)>1 else here
with TemporaryDirectory() as tmp:
    folder=Path(tmp)
    with (session/"sdk.csv").open() as src, (folder/"recording.csv").open("w") as out:
        w=csv.writer(out,lineterminator="\n")
        w.writerow("s event target_mm duration_s lift_mm head_deg gyro left right dock reserved in_position".split())
        for r in csv.DictReader(src):
            w.writerow([r["relative_s"],r["event"],r["target"],.6,r["lift_mm"],r["head_deg"],r["gy"],r["left"],r["right"],r["dock"],"",r["in_position"]])
    subprocess.run(["node",runner,folder.as_uri()+"/"],check=True)
    for name in ("replay","returns"):
        (session/(name+".csv")).write_bytes((folder/(name+".csv")).read_bytes())
