"""Integrate the vertical force on the cube before first shelf contact."""
import numpy as np
import mujoco as mj

class SeatLoad:
    def __init__(self, model, cube):
        self.cube=cube
        self.weight=model.body_mass[cube]*9.81
        self.impulses=np.zeros(4)
        self.loaded_steps=0
        self.two_sides=0
        self.last_loaded=0
        self.steps=0
        self.normal_z=0.

    def sample(self,m,d):
        dt=m.opt.timestep
        sides=set()
        force=np.zeros(4)
        for i,c in enumerate(d.contact):
            ga,gb=map(int,c.geom)
            if self.cube not in (m.geom_bodyid[ga],m.geom_bodyid[gb]):
                continue
            cube_second=m.geom_bodyid[gb]==self.cube
            tool,part=(ga,gb) if cube_second else (gb,ga)
            body=m.body(m.geom_bodyid[tool]).name
            assert body in ("fork","rail0","rail1")
            local=np.zeros(6)
            mj.mj_contactForce(m,d,i,local)
            fz=(local[:3]@c.frame.reshape(3,3))[2]*(1 if cube_second else -1)
            self.normal_z+=local[0]*c.frame[2]*(1 if cube_second else -1)*dt
            if body=="fork":
                index=int("rubber" in m.geom(part).name)
                force[index]+=fz
                if fz>.01*self.weight:
                    sides.add(np.sign(c.pos[1]))
            else:
                force[2+int(body=="rail1")]+=fz
        self.impulses+=force*dt
        self.steps+=1
        if force.sum()>=.5*self.weight:
            self.loaded_steps+=1
            self.last_loaded=self.steps
        self.two_sides+=len(sides)==2

    def finish(self,dt):
        return [self.steps*dt,self.loaded_steps*dt,self.two_sides*dt,self.last_loaded*dt,
                *(self.impulses/(self.weight*self.steps*dt)),self.normal_z/(self.weight*self.steps*dt)]
