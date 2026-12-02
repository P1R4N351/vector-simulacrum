import csv
from functools import partial
from pathlib import Path
from unittest.mock import patch
import xml.etree.ElementTree as ET
import numpy as np
import sys
from tempfile import TemporaryDirectory
here = Path(__file__).resolve().parent
root = here.parents[1]
for folder in (root, root/'evidence/cube-pickup', root/'experiments/righting', root/'evidence/workshop-cube-contact/motor-replay'):
    sys.path.insert(0, str(folder))
from printed_fork import add_printed_fork
import trial
from printed_scene import printed_scene
from simulacrum import params, mjcf

v = params.values(params.load(model='vector_2'))
# Measured centre-plane bar front is +2.20 mm with forward teeth.
# Keep the measured orientation and translate to the SDK's +4 mm front datum.
with TemporaryDirectory() as tmp, (here/'wrist-sensitivity.csv').open('w') as out:
    stock = ET.fromstring(mjcf.build_mjcf(v))
    fork = stock.find(".//body[@name='lift_fork']")
    add_printed_fork(stock, fork, Path(sys.argv[1]), "", v)
    fork.set("name", "fork")
    template = ET.tostring(stock)

    w = csv.writer(out, lineterminator='\n')
    w.writerow(['wrist_dx_mm','approach_reference','command_overtravel_mm','retained_rise_mm','picked_up'])
    for dx in (0,1.8):
        tree = ET.ElementTree(ET.fromstring(template))
        for mesh in tree.findall('.//asset/mesh'):
            verts = np.fromstring(mesh.get('vertex'),sep=' ').reshape(-1,3)
            verts[:,:2] *= -1
            verts[:,0] += dx/1000
            mesh.set('vertex',' '.join(f'{x:.9f}' for x in verts.flat))
        path=Path(tmp)/'wrist-test.xml'
        tree.write(path)
        with patch.object(mjcf,'build_mjcf',partial(printed_scene,path)):
            for ref in (['tip'] if dx==0 else ['tip','chassis']):
                # The normal fixture repositions the chassis to preserve the tip gap.
                # Shortening GAP shifts both start and drive; instead offset the reach measurement.
                original=trial.fork_front_x_mm
                with patch.object(trial,'fork_front_x_mm',lambda sim: original(sim)-(dx if ref=='chassis' else 0)):
                    for push in (3,5,7):
                        with patch.object(trial,'PUSH_MM',push):
                            row=trial.trial(v,0)
                        w.writerow([dx,ref,push,row['rise_after_backing_mm'],row['picked_up']])
                        out.flush()
