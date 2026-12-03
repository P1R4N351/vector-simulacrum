"""Convert one raw docked SDK session to the duration replay format."""
import json
import csv
import math
import sys
from pathlib import Path

source, dest = map(Path, sys.argv[1:])
rows = [json.loads(line) for line in source.read_text().splitlines()]
assert rows[0]["dock"] and rows[-1]["dock"]
pending = None
with dest.open("w") as f:
    w = csv.writer(f, lineterminator="\n")
    w.writerow("s event target_mm duration_s lift_mm head_deg gyro_y left_mmps right_mmps on_dock code".split())
    for r in rows:
        if r["k"] == "s":
            assert r["status"] & 4096
            w.writerow([r["t"],"state","","",r["lift"],math.degrees(r["head"]),r["gyro"][1],r["wl"],r["wr"],1,""])
        elif r.get("name") == "lift":
            assert pending is None
            pending = [r["target_mm"],r["duration_s"]]
            w.writerow([r["t"],"command",*pending])
        elif r.get("name") == "lift_done":
            assert r["code"] == 0 and pending
            w.writerow([r["t"],"return",*pending,"","","","","","",r["code"]])
            pending = None
assert pending is None and sum(r.get("name")=="lift_done" for r in rows)==12
