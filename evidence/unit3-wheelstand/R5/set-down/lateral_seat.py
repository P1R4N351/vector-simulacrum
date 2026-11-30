"""Try guided lateral insertion into the printed fork, then release all applied forces."""
import argparse
import csv
import itertools
import sys
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

here=Path(__file__).resolve().parent
repo=here.parents[3]
sys.path[:0]=[str(repo),str(repo/"evidence/unit3-printed-fork-contact")]
from replay_links import add_links,rail_paths,require_printed_fork
from simulacrum import params

parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument("fixture")
parser.add_argument("--step-ms",type=float,choices=(0.5,1.),default=1.)
parser.add_argument("--loads",action="store_true",help="Record post-release contact impulses")
parser.add_argument("--cube",choices=("fixture","shape","current"),default="fixture",
                    help="Use archived cube, current box geometry only, or current geometry, materials and inertia")
args=parser.parse_args()
if args.loads:
    from seat_load import SeatLoad
load_rows=[]
tree=ET.parse(args.fixture)
require_printed_fork(tree)
if args.cube != "fixture":
    current=ET.parse(repo/"web/public/robot/vector2/vector-free.xml").find(".//body[@name='cube']")
    cube_body=tree.find(".//body[@name='cube']")
    old_material={}
    for geom in cube_body.findall("geom"):
        old_material["rubber" in geom.get("name")]=geom
        cube_body.remove(geom)
    for geom in current.findall("geom"):
        old=old_material["rubber" in geom.get("name")]
        if args.cube=="shape":
            shape={k:geom.get(k) for k in ("name","type","pos","size")}
            geom.attrib=dict(old.attrib,**shape)
        for mask in ("contype","conaffinity"):
            geom.set(mask,old.get(mask))
        cube_body.append(geom)
    if args.cube=="current":
        cube_body.find("inertial").attrib=current.find("inertial").attrib.copy()
add_links(tree,repo)
m=mj.MjModel.from_xml_string(ET.tostring(tree.getroot(),encoding="unicode"))
m.opt.timestep=args.step_ms/1000
dt=m.opt.timestep
v=params.values(params.load(model="vector_2"))
state=np.genfromtxt(here.parent/"state.csv.gz",delimiter=",",names=True)
hold=state[(state["sec"]>=39.415)&(state["sec"]<=39.765)]
height=hold["lift"].mean()
pitch=Rotation.from_euler("y",-hold["pitch"].mean())
axis=np.array([0,0,v["wheel_front_radius_mm"]])/1000
bx,_,bz=v["lift_base_position_mm"]
reach=bx+np.sqrt(v["lift_arm_length_mm"]**2-(height-bz)**2)
wrist=axis+pitch.apply(np.array([reach,0,height])/1000-axis)
rails,rq=rail_paths(repo,*np.zeros((3,1)),np.array([height]))
att=list(csv.DictReader((here.parent/"carry-attitude.csv").open()))[1]
up=np.array([float(att[f"mean_{a}_g"]) for a in "xyz"])
up/=np.linalg.norm(up)
z=np.array([0.,0.,1.])
attitude=Rotation.from_quat(np.r_[np.cross(up,z),1+up@z])
cube=m.body("cube").id
floor=m.geom("table").id
weight=m.body_mass[cube]*9.81
rows=[]
for side,yaw,dx,dz in itertools.product((-1,1),range(0,360,45),(-6,0,6),(-6,0,6,12)):
    d=mj.MjData(m)
    for name,position,rotation in [("fork",wrist,pitch)]+[
            (f"rail{i}",axis+pitch.apply(rails[0,i]-axis),pitch*Rotation.from_quat(rq[0],scalar_first=True)) for i in range(2)]:
        n=m.body(name).mocapid[0]
        d.mocap_pos[n]=position
        d.mocap_quat[n]=rotation.as_quat(scalar_first=True)
    joint=d.joint("cube_root")
    target=wrist+pitch.apply((np.array(v["cube_carry_offset_mm"])+[dx,0,dz])/1000)
    joint.qpos[:3]=target+[0,side*.065,0]
    start=Rotation.from_euler("z",yaw,degrees=True)*attitude
    joint.qpos[3:]=start.as_quat(scalar_first=True)
    mj.mj_forward(m,d)
    assert not d.ncon
    first_tool=None
    # Move the support target toward the center for 0.5 s and hold it for 0.1 s.
    # A bounded spring acts at the center of mass. No orientation servo is used.
    for j in range(round(.6/dt)):
        desired=target+[0,side*.065*max(0,1-j*dt/.5),0]
        com=d.xipos[cube]
        com_offset=com-joint.qpos[:3]
        omega=Rotation.from_quat(joint.qpos[3:],scalar_first=True).apply(joint.qvel[3:])
        vel=joint.qvel[:3]+np.cross(omega,com_offset)
        force=40*(desired-joint.qpos[:3])-2*vel
        force*=min(1.,weight/max(np.linalg.norm(force),1e-12))
        d.xfrc_applied[cube,:3]=force-m.body_mass[cube]*m.opt.gravity
        mj.mj_step(m,d)
        if first_tool is None:
            for contact in d.contact:
                geoms=[int(g) for g in contact.geom]
                if cube in m.geom_bodyid[geoms]:
                    other=next(g for g in geoms if m.geom_bodyid[g]!=cube)
                    first_tool=m.body(m.geom_bodyid[other]).name
                    break
    d.xfrc_applied[:]=0
    q_release=joint.qpos.copy()
    release_up=Rotation.from_quat(q_release[3:],scalar_first=True).inv().apply(z)
    release_error=np.degrees(np.arccos(np.clip(release_up@up,-1,1)))
    if args.loads:
        gauge=SeatLoad(m,cube)
        def com_vz():
            omega=Rotation.from_quat(joint.qpos[3:],scalar_first=True).apply(joint.qvel[3:])
            return joint.qvel[2]+np.cross(omega,d.xipos[cube]-joint.qpos[:3])[2]
        mj.mj_forward(m,d)
        vz_start=com_vz()
    arrival=None
    error350=None
    for j in range(round(.5/dt)+1):
        mj.mj_forward(m,d)
        if any(floor in c.geom for c in d.contact):
            arrival=j*dt
            break
        if j==round(.35/dt):
            gravity=Rotation.from_quat(joint.qpos[3:],scalar_first=True).inv().apply(z)
            error350=np.degrees(np.arccos(np.clip(gravity@up,-1,1)))
        if args.loads:
            gauge.sample(m,d)
        mj.mj_step(m,d)
    if args.loads:
        values=gauge.finish(dt)
        balance=(com_vz()-vz_start)/(9.81*values[0])+1
        load_rows.append([side,yaw,dx,dz,release_error,*values,balance])
    rows.append([side,yaw,dx,dz,1000*q_release[1],release_error,first_tool,arrival,error350])
suffix=f"{args.step_ms:g}ms"
if args.cube!="fixture":
    suffix=f"{args.cube}-{suffix}"
with (here/f"lateral-{suffix}.csv").open("w") as f:
    w=csv.writer(f,lineterminator="\n")
    w.writerow("side yaw_deg forward_mm vertical_mm release_y_mm release_gravity_error_deg first_contact_body first_floor_s gravity_error_at_350ms_deg".split())
    w.writerows(rows)
print(suffix, "held at 350ms",sum(r[-1] is not None for r in rows),"longest floor",max(r[-2] for r in rows if r[-2] is not None))

if args.loads:
    with (here/f"seat-load-{suffix}.csv").open("w") as f:
        w=csv.writer(f,lineterminator="\n")
        w.writerow("side yaw_deg forward_mm vertical_mm gravity_error_deg interval_s half_weight_s bilateral_fork_s last_half_weight_s shell_weight rubber_weight rail0_weight rail1_weight normal_weight momentum_weight".split())
        w.writerows(load_rows)
