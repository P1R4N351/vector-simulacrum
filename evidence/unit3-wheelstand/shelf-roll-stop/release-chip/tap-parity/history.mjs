import {readFileSync,writeFileSync} from "node:fs";
import {CubeSensor} from "../../../../../web/src/sim/cube_sensor.js";

const file = name => new URL(name,import.meta.url);
const values=JSON.parse(readFileSync(file("../../../../../web/public/robot/vector2/model.json"))).values;
const lines=["release,phase_ms,initial_refractory_frames,first_packet_step_ms,counter_at_anchor,relative_1,relative_2,relative_3,matched"];
for (const [run,phases,slot] of [["shelf",[10,15],1],["pickup",[0,5],0]]) {
  const table=readFileSync(file(run+"-frames.csv"),"utf8").trim().split("\n").slice(1).map(s=>s.split(",").map(Number));
  const packets=readFileSync(process.argv[run==="shelf"?2:3],"utf8").trim().split("\n").slice(1).map(s=>s.split(",").map(Number));
  for(const phase of phases) {
    const frames=table.filter(r=>r[0]===phase);
    const words=packets.filter(r=>r[2]===phase);
    const low=words.findIndex((r,i)=>r[6]===slot && i+1<words.length && [r,words[i+1]].every(s=>Math.hypot(...s.slice(7,10))<.05*8192));
    if(low<0) throw Error("missing physical alignment");
    const times=Array.from({length:4},(_,i)=>words[low-slot+3*i][3]*5);
    // With an odd 5 ms phase the first frame boundary occurs after 1 ms.
    const origin=(1050+phase)%values.cube_accel_frame_period_ms;
    for(let rem=0;rem<=80;rem++){
      const sensor=new CubeSensor(values,.002,42,[0,0,1]);
      sensor.previousZ=frames[0][2]-frames[0][3];
      sensor.debounce=rem;
      const counts=[];
      let j=0;
      for(const t of times){
        while(j<frames.length && frames[j][1]-origin<=t){
          sensor.buffered=0;
          sensor.store([0,0,frames[j][2]]);
          if(rem===0 && sensor.taps!==frames[j][7]) throw Error("detector replay mismatch");
          j++;
        }
        counts.push(sensor.taps);
      }
      const deltas=counts.slice(1).map(c=>c-counts[0]);
      const match=deltas.every((v,i)=>v===Number(run==="shelf"&&i===2));
      lines.push([run,phase,rem,times[0],counts[0],...deltas,+match].join(","));
    }
  }
}
writeFileSync(file("history.csv"),lines.join("\n")+"\n");
