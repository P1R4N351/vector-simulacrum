import {readFileSync} from 'node:fs';
import {CubeSensor} from '../../../web/src/sim/cube_sensor.js';

const {values} = JSON.parse(readFileSync(new URL('../../../web/public/robot/vector2/model.json',import.meta.url)));
const dt = values.sim_timestep_ms/1000;
const n = Number(process.argv[2]);
if (!Number.isInteger(n) || n < 16) throw Error('Expected a packet count');
const force = [0,0,1];
for (let seed=1; seed<=32; seed++) {
  const cube = new CubeSensor(values,dt,seed,force);
  const output = new Int16Array(n*9);
  let received = 0;
  let previous;
  const limit = Math.ceil((n+1)*3*cube.tickPeriod/dt);
  for (let i=1; i<=limit && received<n; i++) {
    cube.step(i*dt,force);
    if (cube.packet && cube.packet !== previous) {
      previous = cube.packet;
      output.set(previous.slots.flat(),received++*9);
    }
  }
  if (received !== n) throw Error('Incomplete replay');
  process.stdout.write(Buffer.from(output.buffer));
}
