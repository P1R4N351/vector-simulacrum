"""Run the stock docked model on recorded command times and requested durations."""
import csv
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory

base = Path(sys.argv[1]).resolve() if len(sys.argv) > 1 else Path(__file__).resolve().parent
runner = base.parents[1] / 'workshop-joints-20261127/lift-duration/replay.mjs'
with (base / 'sdk.csv').open() as source, TemporaryDirectory() as tmp:
    path = Path(tmp)
    with (path / 'recording.csv').open('w') as dest:
        w = csv.writer(dest, lineterminator='\n')
        w.writerow('s event target_mm duration_s lift_mm head_deg gyro left right dock reserved in_position'.split())
        for r in csv.DictReader(source):
            w.writerow([r['relative_s'],r['event'],r['target'],r['duration_s'],r['lift_mm'],r['head_deg'],r['gy'],r['left'],r['right'],r['dock'],'',r['in_position']])
    subprocess.run(['node',runner,path.as_uri()+'/'],check=True)
    for name in ('replay.csv','returns.csv'):
        (base/name).write_bytes((path/name).read_bytes())
