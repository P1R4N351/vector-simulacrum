// Replay each complete command stream on the canonical browser dock.
import {readFileSync,writeFileSync} from "node:fs";
import {VectorSim,CONTROL_OVERRIDE} from "../../../web/src/sim/robot.js";
import {mujoco,readJson,readText} from "../../../web/test/helpers.js";
const liftOnly=process.argv[3]==="lift"; const offsetMs=Number(process.argv[2] ?? 0);
const resetAtServo=process.argv[5]==="servo-reset";
const Simulator=resetAtServo ? (await import("./stop-release/servo.mjs")).DelayedLiftReset : VectorSim;
const input=["../repeat/unit1.jsonl","../unit2.jsonl","../repeat/unit3.jsonl","unit4.jsonl","unit5.jsonl"];
const holdout=process.argv[4]==="holdout1";
const read=p=>readFileSync(new URL(p,import.meta.url),"utf8");
for(const [i,p] of input.entries()){
 if(holdout && i<3) continue;
 const rows=read((holdout ? "holdout1/" : "")+p).trim().split("\n").map(JSON.parse);
 const states=rows.filter(r=>r.k==="s"), commands=rows.filter(r=>r.name==="head"||r.name==="lift");
 const first=states[0], prefix="public/robot/"+(i===2?"vector2/":"");
 const {values,derived}=readJson(prefix+"model.json");
 const sim=new Simulator(await mujoco(),{values,derived,xml:readText(prefix+"vector-contact42-free-dock.xml"),startDocked:true,controlLevel:CONTROL_OVERRIDE,noiseSeed:42,headDeg:first.head*180/Math.PI,liftMm:first.lift});
 let c=0,n=0;const out=[];
 try{
  for(let k=0;n<states.length;k++){
   const t=first.t+k*sim.dt;
   while(n<states.length && states[n].t<t+sim.dt-1e-9){
    const s=sim.state;out.push([states[n++].t,s.head_angle_rad*180/Math.PI,s.lift_height_mm,-s.gyro_radps[1]*180/Math.PI,+sim.chargerContact].join(","));
   }
   while(c<commands.length && commands[c].t+((!liftOnly || commands[c].name==="lift") ? offsetMs : 0)/1000<=t){
    const q=commands[c++];const a=q.name==="head"?sim.setHeadAngle(q.deg):sim.setLiftHeight(32+60*q.norm);
    if(!a||a.done&&!a.ok)throw Error("command refused");
   }
   sim.tick(1);
  }
  if(c!==commands.length)throw Error("incomplete command replay");
  writeFileSync(new URL((holdout ? "holdout1/" : "")+(resetAtServo ? "reset-unit" : liftOnly ? "liftOnly-unit" : offsetMs ? "offset-unit" : "canonical-unit")+(i+1)+".csv",import.meta.url),"t,head,lift,pitch_speed,on_dock\n"+out.join("\n")+"\n");
 }finally{sim.dispose()}
}
