"""Replay unmodified physical commands in the canonical runtime."""
from concurrent.futures import ThreadPoolExecutor
import csv
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory

base=Path(__file__).resolve().parent
root=base.parent
runner=root.parent/'workshop-joints-20261127/lift-duration/replay.mjs'
sessions=('pace-repeat','reissue','near-targets','height-crossover','speed-crossover','target-crossover')
def run(session):
    with TemporaryDirectory() as temp, (root/session/'sdk.csv').open() as f:
        path=Path(temp)
        with (path/'recording.csv').open('w') as out:
            w=csv.writer(out,lineterminator='\n')
            w.writerow('s event target_mm duration_s lift_mm head_deg gyro left right dock reserved in_position'.split())
            for r in csv.DictReader(f):
                w.writerow([r['relative_s'],r['event'],r['target'],r.get('duration_s') or .6,r['lift_mm'],r['head_deg'],r['gy'],r['left'],r['right'],r['dock'],'',r['in_position']])
        subprocess.run(['node',runner,path.as_uri()+'/'],check=True)
        with (path/'returns.csv').open() as ret:
            assert all(r['result']=='completed' for r in csv.DictReader(ret))
        (base/(session+'.csv')).write_bytes((path/'replay.csv').read_bytes())

if __name__=='__main__':
    with ThreadPoolExecutor(max_workers=2) as pool:
        list(pool.map(run,sessions))
