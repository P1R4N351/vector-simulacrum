"""Measure cube support and replay photo-derived horizontal spans at two fixed releases."""
import csv
import gzip
import hashlib
import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import xml.etree.ElementTree as ET

import matplotlib.pyplot as plt
import numpy as np

here = Path(__file__).resolve().parent
base = here.parents[1]
scene = base.parents[2]/'web/public/robot/vector2/vector-free.xml'
obj = Path(sys.argv[1])
assert hashlib.sha256(obj.read_bytes()).hexdigest()=='32d426fe57344bf8a398ecec648b3c0232e221bb8f75a9c3b74be3ec589b6b7e'
vertices, used = [],set()
for line in obj.read_text().splitlines():
    if line.startswith('v '): vertices.append(list(map(float,line.split()[1:4])))
    if line.startswith('f '): used.update(int(w.split('/')[0])-1 for w in line.split()[1:])
optical = np.array(vertices)[sorted(used)]*1000

def read(path):
    with (gzip.open if path.suffix=='.gz' else open)(path,'rt') as f: return list(csv.DictReader(f))

def xyz(rows):
    return np.array([[int(r[k]) for k in 'xyz'] for r in rows])/8192

rows = []
fig, panels = plt.subplots(2,2,figsize=(9,6),layout='constrained')
with TemporaryDirectory() as tmp:
    tmp = Path(tmp)
    for label in ['Canonical','Photo widths']:
        tree = ET.parse(scene)
        c,h,pads = [],[],[]
        for g in tree.find('.//body[@name="cube"]').findall('geom'):
            pos,half = [np.fromstring(g.get(k),sep=' ')*1000 for k in ('pos','size')]
            pad = g.get('name').startswith('cube_rubber_')
            if label=='Photo widths':
                for axis in [0,1]:
                    ends=pos[axis]+np.array([-1,1])*half[axis]
                    new=np.sign(ends)*np.interp(abs(ends),[0,21,22.65340914 if pad else 22.5],
                                                        [0,21,22.35 if pad else 21.75])
                    pos[axis],half[axis]=new.mean(),np.diff(new)[0]/2
                for k,arr in [('pos',pos),('size',half)]: g.set(k,' '.join(map(str,arr/1000)))
            c.append(pos);h.append(half);pads.append(pad)
        c,h,pads=map(np.array,[c,h,pads])
        tree.write(tmp/'scene.xml')
        for i,(run,source,stamp,slot) in enumerate([
            ('shelf',base/'S22B/cube.csv.gz',37.020336,1),('pickup',base.parent/'R5/cube.csv.gz',39.980848,0)]):
            out=tmp/'packet.csv'
            env={**os.environ,'VECTOR_PACKET_CSV':str(out),'VECTOR_RELEASE_POSE_CSV':str(tmp/'pose.csv')}
            if label=='Photo widths': env['VECTOR_RELEASE_SCENE']=str(tmp/'scene.xml')
            subprocess.run(['node','browser_impact_slip.mjs',run,'--rotation-sweep','--camera-midpoint'],
                           cwd=base,env=env,check=True)
            packets = read(out)
            if label=='Canonical': assert packets==read(base/f'release-pitch/{run}-mid.csv.gz')
            pose=read(tmp/'pose.csv')
            w,x,y,z = np.array([[float(r[k]) for k in ('qw','qx','qy','qz')] for r in pose]).T
            down=-np.array([2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)])
            support=c@down+h@abs(down)
            rubber=support[pads].max(0)
            shell=support[~pads].max(0)
            gap=rubber-shell
            visual=rubber-(optical@down).max(0)
            time=[float(r['time_ms']) for r in pose]
            panels[0,i].plot(time,gap,label=label)
            phys=read(source)
            ix=next(n for n,r in enumerate(phys) if float(r['sec'])==stamp and int(r['slot'])==slot)
            obs=xyz(phys[ix:ix+10])
            for p in range(0,30,5):
                seq=xyz([r for r in packets if int(r['phase_ms'])==p])
                hits=[j for j in range(slot,len(seq)-9,3) if np.linalg.norm(seq[j:j+2],axis=1).max()<.05]
                assert len(hits)<=1
                impact=tail=None
                if hits:
                    err=(seq[hits[0]:hits[0]+10]-obs)**2
                    impact,tail=np.sqrt(err[2:5].mean()),np.sqrt(err[5:].mean())
                rows.append([run,label,p,gap[0],visual[0],impact,tail])
            good=[r for r in rows if r[:2]==[run,label] and r[-2] is not None]
            panels[1,i].plot([r[2] for r in good],[r[-2] for r in good],'o--',label=label)
            panels[0,i].set(title=run.capitalize(),xlim=(0,150),xlabel='Time after release (ms)')
            print(run,label,'initial shell/visual clearance',gap[0],visual[0],'scores',[(r[2],r[-2]) for r in good])
panels[0,0].set_ylabel('Shell clearance at pad support (mm)')
panels[1,0].set_ylabel('Three-slot XYZ error (g RMS)')
for ax in panels[1]:ax.set_xlabel('Qualifying packet phase (ms)')
panels[0,0].legend()
fig.savefig(here/'geometry.png',dpi=150)
with (here/'scores.csv').open('w') as f:
    writer=csv.writer(f,lineterminator='\n')
    writer.writerow(['run','geometry','phase_ms','initial_shell_clearance_mm','initial_optical_clearance_mm','impact_rmse_g','following_rmse_g'])
    writer.writerows(rows)
