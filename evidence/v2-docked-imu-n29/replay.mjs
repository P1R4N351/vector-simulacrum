import {readFileSync, writeFileSync} from 'node:fs';
import {VectorSim} from '../../web/src/sim/robot.js';
import {mujoco, readJson, readText} from '../../web/test/helpers.js';
const file = name => new URL(name, import.meta.url);
const rows = readFileSync(file(process.argv[2] ?? 'physical.csv'), 'utf8').trim().split('\n').slice(1).map(row => row.split(',').map(Number));
const path = 'public/robot/vector2/';
const {values, derived} = readJson(path+'model.json');
const sim = new VectorSim(await mujoco(), {values, derived, xml:readText(path+'vector-contact42-free-dock.xml'),
  startDocked:true, calmMode:true, noiseSeed:Number(process.argv[4] ?? 42), headDeg:rows[0][7]*180/Math.PI, liftMm:rows[0][9]});
const output = ['sec,ax,ay,az,gx,gy,gz'];
try {
  sim.tick(Math.round(3/sim.dt));
  const zero = sim.state.time_s;
  for (const [t] of rows) {
    const target = zero + t - rows[0][0];
    while (sim.tick_*sim.dt < target-sim.dt/2) sim.tick(1);
    if (!sim.chargerContact || !sim.calmMode) throw Error('Lost calm dock contact');
    output.push([t,...sim.state.accel_mmps2,...sim.state.gyro_radps].join(','));
  }
  writeFileSync(file(process.argv[3] ?? 'canonical.csv'), output.join('\n')+'\n');
} finally {sim.dispose();}
