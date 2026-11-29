"""Transfer per-axis fresh-sample scatter from run A to two separate captures."""
from pathlib import Path
import csv
import numpy as np
root = Path(__file__).resolve().parent
def scatter(path):
    data = np.genfromtxt(path,delimiter=",",names=True)
    acc = np.column_stack([data[k] for k in ("ax","ay","az")]) / 9.80665
    fresh = np.r_[True, np.any(np.diff(acc,axis=0)!=0,axis=1)]
    return acc[fresh][12:].std(axis=0,ddof=1)
fitted = scatter(root/'physical.csv')
prior = root.parent/'docked-idle-imu'/'unit-C.csv'
with (root/'transfer.csv').open('w') as stream:
    w=csv.writer(stream,lineterminator='\n')
    w.writerow('trial observed_x_mg observed_y_mg observed_z_mg common_mae_mg fitted_mae_mg'.split())
    for label,path in [('fit A',root/'physical.csv'),('held-out B',root/'physical-b.csv'),('prior shelf C',prior)]:
        sd=scatter(path)
        row=[label,*sd,np.mean(abs(sd-1.26)),np.mean(abs(sd-fitted))]
        w.writerow(row)
        print(*row)
