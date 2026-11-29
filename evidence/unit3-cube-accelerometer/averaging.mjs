import { readFileSync } from "node:fs";
import { CubeSensor } from "../../web/src/sim/cube_sensor.js";

const {values: v} = JSON.parse(readFileSync(new URL("../../web/public/robot/vector2/model.json",import.meta.url)));
const {meanCounts, packets} = JSON.parse(readFileSync(0,"utf8"));
const force = meanCounts.map((x,i)=>(x/v.cube_accel_counts_per_g-v.cube_accel_bias_mg[i]/1000)/v.cube_accel_scale[i]);
const step = v.sim_timestep_ms/1000;
for(let seed=1;seed<=32;seed++){
  const cube = new CubeSensor(v,step,seed,force);
  let last=null;
  const means=[];
  const limit=Math.ceil((packets+2)*3*cube.tickPeriod/step);
  for(let i=1;i<=limit && means.length<packets;i++){
    cube.step(i*step,force);
    if(cube.packet && cube.packet!==last){
      last=cube.packet;
      means.push([0,1,2].map(axis=>cube.packet.slots.reduce((sum,s)=>sum+s[axis],0)/3));
    }
  }
  if(means.length!==packets) throw Error("Incomplete cube packet simulation");
  console.log(JSON.stringify(means));
}
