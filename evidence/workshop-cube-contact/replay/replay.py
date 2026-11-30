"""Replay measured robot kinematics while MuJoCo advances a free cube."""
import csv
import sys
from pathlib import Path
import matplotlib.pyplot as plt
import mujoco as mj
import numpy as np
from simulacrum import params,mjcf

here=Path(__file__).resolve().parent
scene,trace=map(Path,sys.argv[1:3])
rows=list(csv.reader(trace.open()))
def events(tag):return [r for r in rows if r[1]==tag]
start,end=[float(next(r for r in events(key) if r[2]=='roll2')[0]) for key in ('begin','end')]
st=np.array([[float(r[i]) for i in (0,10,11,12,2,14)] for r in events('state')])
obs=np.array([[float(r[i]) for i in (0,4,5,6,7,8,9,10)] for r in events('seen') if r[3]=='2' and r[11]=='5'])
initial=obs[obs[:,0]<=start][-1]
visible=obs[(obs[:,0]>start)&(obs[:,0]<end)]
offset=np.array([np.interp(start,st[:,0],st[:,i]) for i in (1,2)])
v=params.values(params.load())
m=mj.MjModel.from_xml_path(str(scene));dt=m.opt.timestep
time=start+np.arange(int((end-start)/dt)+1)*dt
path=np.stack([np.interp(time,st[:,0],st[:,i]) for i in range(1,6)],axis=1)
path[:,:2]=(path[:,:2]-offset)/1000
path[:,3]=[mjcf.lift_angle_of_height(v,h) for h in path[:,3]]
velocity=np.gradient(path,dt,axis=0)
def angle(q,q0):
    return np.degrees(2*np.arccos(np.clip(abs(q@q0)/(np.linalg.norm(q)*np.linalg.norm(q0)),0,1)))
# Integrate the measured lateral head gyro, then remove the -Y head hinge rotation.
gy=np.array([float(r[4]) for r in events('state')])
rate=np.interp(time,st[:,0],gy)
pitch=np.r_[0,np.cumsum(.5*(rate[1:]+rate[:-1])*dt)]+path[:,4]-path[0,4]
pitch_rate=np.gradient(pitch,dt)
def run(dx, rocking=False, contact_log=None):
    d=mj.MjData(m)
    def impose(i):
        x,y,yaw,lift,head=path[i]
        p=pitch[i] if rocking else 0.
        # Let the chassis pivot about its rear ground point when the nose rises.
        height=-.048*np.sin(min(0.,p))
        cy,sy=np.cos(yaw/2),np.sin(yaw/2)
        cp,sp=np.cos(p/2),np.sin(p/2)
        j=d.joint('root');j.qpos[:]=[x,y,height,cy*cp,-sy*sp,cy*sp,sy*cp]
        pd=pitch_rate[i] if rocking else 0.
        zd=-.048*np.cos(p)*pd if p<0 else 0.
        j.qvel[:]=[*velocity[i,:2],zd,-np.sin(p)*velocity[i,2],pd,np.cos(p)*velocity[i,2]]
        for n,q,qd in [('lift',lift,velocity[i,3]),('wrist',-lift,-velocity[i,3]),('head',head,velocity[i,4])]:
            j=d.joint(n+'_joint');j.qpos[0]=q;j.qvel[0]=qd
    cube=d.joint('cube_root')
    cube.qpos[:]=[*((initial[1:3]-offset)/1000),initial[3]/1000,*initial[4:]]
    cube.qpos[:2]+=dx/1000*np.array([np.cos(path[0,2]),np.sin(path[0,2])])
    for _ in range(250):impose(0);mj.mj_step(m,d)
    base=cube.qpos.copy();out=[]
    for i,t in enumerate(time):
        impose(i);mj.mj_step(m,d)
        if contact_log is not None:
            contact_log.sample(d, t-start, mjcf.lift_height_of_angle(v,path[i,3]))
        if i%10==0 or i==len(time)-1:
            out.append([t-start,angle(cube.qpos[3:],base[3:]),np.linalg.norm(cube.qpos[:2]-base[:2])*1000])
    return np.array(out)
fig,axes=plt.subplots(2,1,figsize=(8,5),sharex=True)
for dx,rocking in [(-2,False),(0,False),(2,False),(0,True)]:
    contact_log = None
    if dx == 0 and not rocking:
        from contact_forces import CubeContacts
        contact_log = CubeContacts(m)
    sim=run(dx,rocking,contact_log)
    if contact_log is not None:
        contact_log.save(here, time-start, [mjcf.lift_height_of_angle(v,q) for q in path[:,3]])
    label='gyro pitch' if rocking else f'{dx:+d} mm, level'
    np.savetxt(here/f'replay_{dx}_{int(rocking)}.csv',sim,fmt='%.5f',delimiter=',',header='s,rotation_deg,horizontal_travel_mm',comments='')
    for i,ax in enumerate(axes):ax.plot(sim[:,0],sim[:,1+i],label=label,alpha=.95 if dx==0 else .55)
    print(label,sim[-1],sim[:,1:].max(axis=0))
for ax,ys in zip(axes,[[angle(p[4:],initial[4:]) for p in visible],np.linalg.norm(visible[:,1:3]-initial[1:3],axis=1)]):
    ax.scatter(visible[:,0]-start,ys,label='Physical marker',c='black',s=12,zorder=5)
axes[0].set_ylabel('Rotation (°)');axes[1].set_ylabel('Horizontal travel (mm)')
axes[0].set_title('Unpowered cube roll · measured robot trajectory');axes[1].set_xlabel('Time from roll command (s)');axes[0].legend(ncol=3)
fig.tight_layout();fig.savefig(here/'roll-replay.png',dpi=160)
print('physical',angle(visible[-1,4:],initial[4:]),np.linalg.norm(visible[-1,1:3]-initial[1:3]))
