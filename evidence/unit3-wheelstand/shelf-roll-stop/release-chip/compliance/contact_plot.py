"""Contact force and chip specific force at the frozen baseline phases."""
import csv
import gzip
import os
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory

import matplotlib.pyplot as plt
import numpy as np

here = Path(__file__).resolve().parent
base = here.parents[1]
fig, panels = plt.subplots(2, 2, figsize=(10, 5.7), sharex=True, layout='constrained')
summary = []
with TemporaryDirectory() as tmp:
    packet, contacts = [Path(tmp)/name for name in ('packet.csv', 'contacts.csv')]
    for i,(run,phase) in enumerate([('shelf',10), ('pickup',0)]):
        subprocess.run(['node','browser_impact_slip.mjs',run,'--rotation-sweep','--camera-midpoint'],
                       cwd=base, check=True, env={**os.environ,'VECTOR_PACKET_CSV':str(packet),
                                                  'VECTOR_RELEASE_CONTACT_CSV':str(contacts)})
        with gzip.open(base/f'release-pitch/{run}-mid.csv.gz','rt') as original, packet.open() as result:
            assert list(csv.DictReader(original)) == list(csv.DictReader(result))
        r = np.genfromtxt(contacts,delimiter=',',names=True)
        r = r[r['phase_ms']==phase]
        t = r['after_release_ms']
        assert np.array_equal(t, np.arange(1,201))
        assert np.all(r['other_N']==0)
        rubber, shell = r['rubber_N'],r['shell_N']
        force = np.linalg.norm(np.array([r[f'raw_{a}_g'] for a in 'xyz']),axis=0)
        p = np.genfromtxt(packet,delimiter=',',names=True)
        p = p[p['phase_ms']==phase]
        nominal = 5*p['step_after_release'] - 10*(2-p['slot'])
        measured = np.linalg.norm(np.array([p[a] for a in 'xyz']),axis=0)/8192
        ax, chip = panels[:,i]
        ax.stackplot(t,rubber,shell,labels=['Rubber corners','Plastic shell'],colors=['#638c85','#edb27a'])
        chip.plot(t,force,color='#5d6082',label='1 ms simulated chip input')
        chip.plot(nominal,measured,'ko',markersize=3,label='Retained packet slot')
        chip.set(xlabel='Time from simulated release (ms)',xlim=(0,120))
        ax.set_title(run.capitalize())
        window = t<=60
        peak = np.argmax(force)
        summary.append([run,phase,t[rubber>.001][0],t[shell>.001][0],
                        shell[window].sum()/(shell[window]+rubber[window]).sum(),t[peak],
                        force[peak],rubber[peak],shell[peak],measured.max()])
panels[0,0].set_ylabel('Normal force (N)')
panels[1,0].set_ylabel('Specific force magnitude (g)')
panels[0,0].legend(fontsize=8)
panels[1,0].legend(fontsize=8)
fig.savefig(here/'contact-load.png',dpi=160)
with (here/'contact-load.csv').open('w') as f:
    w=csv.writer(f,lineterminator='\n')
    w.writerow(['run','phase_ms','first_rubber_ms','first_shell_ms','shell_fraction_first_60ms',
                'peak_time_ms','peak_input_g','rubber_at_peak_N','shell_at_peak_N','peak_retained_g'])
    w.writerows(summary)
print(summary)
