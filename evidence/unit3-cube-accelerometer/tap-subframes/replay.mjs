import {readFileSync} from "node:fs";
import {CubeSensor} from "../../../web/src/sim/cube_sensor.js";

const values = JSON.parse(readFileSync(new URL("../../../web/public/robot/model.json", import.meta.url))).values;
const steps = values.cube_tick_ms / values.cube_accel_frame_period_ms;
if (steps !== 5) throw Error("Revisit the subframe construction for this chip clock");
const packets = JSON.parse(readFileSync(0,"utf8"));
const predictions = {};
for (const mode of ["hold","linear"]) {
  const sensor = new CubeSensor(values,.002,42,[0,0,1]);
  let last = packets[0][0];
  sensor.previousZ = last;
  predictions[mode] = packets.map(packet => {
    const before = sensor.taps;
    for (const z of packet) {
      for (let k=1; k<=steps; k++) {
        const next = mode === "linear" ? Math.round(last + (z-last)*k/steps) : (k===steps ? z : last);
        sensor.store([0,0,next]);
      }
      sensor.buffered = 0; // FIFO drained once per cube tick; retain detector state.
      last = z;
    }
    return (sensor.taps-before+256)%256;
  });
}
process.stdout.write(JSON.stringify(predictions));
