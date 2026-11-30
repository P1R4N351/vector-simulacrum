"""Check whether the printed fork can maintain the observed pre-lowering hold."""
import csv
import itertools
from pathlib import Path
import sys
from xml.etree import ElementTree as ET
import mujoco as mj
import numpy as np
import matplotlib.pyplot as plt
from scipy.spatial.transform import Rotation

here=Path(__file__).resolve().parent
repo=here.parents[3]
sys.path[:0]=[str(repo), str(repo/"evidence/unit3-printed-fork-contact")]
from replay_links import add_links, rail_paths, require_printed_fork
from simulacrum import params

tree=ET.parse(sys.argv[1])
require_printed_fork(tree)
add_links(tree,repo)
m=mj.MjModel.from_xml_string(ET.tostring(tree.getroot(),encoding="unicode"))
v=params.values(params.load(model="vector_2"))
s=np.genfromtxt(here.parent/"state.csv.gz",names=True,delimiter=",")
att=list(csv.DictReader((here.parent/"carry-attitude.csv").open()))
up=np.array([float(att[1][f"mean_{a}_g"]) for a in "xyz"])
up/=np.linalg.norm(up)
vertical=np.array([0.,0.,1.])
attitude=Rotation.from_quat(np.r_[np.cross(up,vertical),1+up@vertical])
base,_,z=v["lift_base_position_mm"]
axis=np.array([0.,0.,v["wheel_front_radius_mm"]*.001])
floor=m.geom("table").id
out=[]
for dt in (.001,.0005):
    m.opt.timestep=dt
    time=np.arange(39.415346,40.216,dt)
    height=np.interp(time,s["sec"],s["lift"])
    pitch=Rotation.from_euler("y",-np.interp(time,s["sec"],s["pitch"])[:,None])
    reach=base+np.sqrt(v["lift_arm_length_mm"]**2-(height-z)**2)
    wrist=axis+pitch.apply(.001*np.column_stack([reach,np.zeros(len(time)),height])-axis)
    rails,rq=rail_paths(repo,*np.zeros((3,len(time))),height)
    paths=[wrist]+[axis+pitch.apply(rails[:,i]-axis) for i in range(2)]
    qs=[pitch.as_quat(scalar_first=True)]+[(pitch*Rotation.from_quat(rq,scalar_first=True)).as_quat(scalar_first=True)]*2
    ids=[m.body(b).mocapid[0] for b in ("fork","rail0","rail1")]
    d=mj.MjData(m)
    for seat,yaw,dx,dy,dz in itertools.product(("clear","contact"),range(0,360,45),(-6,0,6),(-3,0,3),(-6,0,6,12)):
        mj.mj_resetData(m,d)
        q=d.joint("cube_root").qpos
        q[:3]=wrist[0]+pitch[0].apply(.001*(np.array(v["cube_carry_offset_mm"])+[dx,dy,dz]))
        q[3:]=(Rotation.from_euler("z",yaw,degrees=True)*attitude).as_quat(scalar_first=True)
        floor_time=None
        outcome="held"
        touched=False
        for j,t in enumerate(time):
            for b,pos,quat in zip(ids,paths,qs):
                d.mocap_pos[b]=pos[j]
                d.mocap_quat[b]=quat[j]
            mj.mj_forward(m,d)
            if j==0:
                overlap=max([0.]+[-c.dist*1000 for c in d.contact])
                if overlap>0:
                    outcome="initial overlap"
                    break
                if seat=="contact":
                    # First vertical touch, then back off one 0.1 mm increment.
                    while not d.ncon and q[2]>0:
                        q[2]-=.0001
                        mj.mj_forward(m,d)
                    if any(floor in c.geom for c in d.contact):
                        outcome="no fork beneath seat"
                        break
                    q[2]+=.0001
                    mj.mj_forward(m,d)
                    assert not d.ncon
            if any(floor in c.geom for c in d.contact):
                outcome="floor"
                floor_time=t
                break
            touched=touched or d.ncon>0
            mj.mj_step(m,d)
        out.append((seat,dt*1000,yaw,dx,dy,dz,outcome,overlap,int(touched),floor_time))
with (here/"coupled-hold.csv").open("w") as f:
    w=csv.writer(f,lineterminator="\n")
    w.writerow("start step_ms yaw_deg forward_mm lateral_mm vertical_mm outcome initial_overlap_mm touched_before_floor first_floor_record_s".split())
    w.writerows(out)
fig,ax=plt.subplots(figsize=(8,4),layout="constrained")
for seat,dt in itertools.product(("clear","contact"),(.5,1.)):
    valid=[r for r in out if r[0]==seat and r[1]==dt and r[6] in ("held","floor")]
    arrivals=sorted(r[-1] for r in valid if r[-1] is not None)
    print(seat,dt,len(valid),len(arrivals),min(arrivals),max(arrivals),sum(r[-2] for r in valid))
    ax.step([time[0],*arrivals,time[-1]],[100,*[100*(1-i/len(valid)) for i in range(1,len(arrivals)+1)],100*(1-len(arrivals)/len(valid))],where="post",label=f"{seat}, {dt:g} ms")
ax.axvspan(39.764654,39.819705,color=".84",label="First measured lift descent interval")
ax.axvline(39.935880,color="k",ls=":",label="First visible fork gap")
ax.set(xlabel="Recording time (s)",ylabel="Clear starts still off the floor (%)",ylim=(-4,104))
ax.legend(fontsize=8)
fig.savefig(here/"coupled-hold.png",dpi=160)
