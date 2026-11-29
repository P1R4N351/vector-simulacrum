"""Combine angle replays made by browser_impact_slip.mjs and verify the zero-angle control."""
import csv
import gzip
from pathlib import Path
import sys

here=Path(__file__).resolve().parent
source=Path(sys.argv[1])
with gzip.open(here/"azimuth-packets.csv.gz","wt") as packets, (here/"azimuth-travel.csv").open("w") as travel:
    for run in ("shelf","pickup"):
        for angle in range(0,360,45):
            path=source/f"{run}-{angle}.csv"
            if angle==0:
                with gzip.open(here/f"../../release-pitch/{run}-mid.csv.gz","rb") as control:
                    assert control.read()==path.read_bytes()
            for src,dst in ((path,packets),(Path(str(path)+".travel.csv"),travel)):
                with src.open() as f:
                    rows=csv.reader(f)
                    head=next(rows)
                    writer=csv.writer(dst,lineterminator="\n")
                    if run=="shelf" and angle==0:
                        writer.writerow(["run","angle",*head])
                    writer.writerows([run,angle,*row] for row in rows)
