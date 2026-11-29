import {readFileSync, writeFileSync} from 'node:fs';
import {VectorSim} from '../../web/src/sim/robot.js';
import {mujoco, readJson, readText} from '../../web/test/helpers.js';
const file = name => new URL(name, import.meta.url);
const [header,...rows] = readFileSync(file(process.argv[2] ?? 'physical.csv'), 'utf8').trim().split('\n').map(row => row.split(','));
const path = 'public/robot/vector2/';
const {values, derived} = readJson(path+'model.json');
if (process.argv[5] === 'common') values.calm_docked_accel_noise_axis_scale = [1,1,1];
const sim = new VectorSim(await mujoco(), {values, derived, xml:readText(path+'vector-contact42-free-dock.xml'),
  startDocked:true, calmMode:true, noiseSeed:Number(process.argv[4] ?? 42), headDeg:Number(rows[0][header.indexOf('head_rad')])*180/Math.PI, liftMm:Number(rows[0][header.indexOf('lift_mm')])});
const output = ['sec,ax,ay,az,gx,gy,gz'];
try {
  sim.tick(Math.round(3/sim.dt));
  const zero = sim.state.time_s;
  for (const [t] of rows) {
    const target = zero + (Number(t) - Number(rows[0][0]));
    while (sim.tick_*sim.dt < target-sim.dt/2) sim.tick(1);
    if (!sim.chargerContact || !sim.calmMode) throw Error('Lost calm dock contact');
    output.push([t,...sim.state.accel_mmps2,...sim.state.gyro_radps].join(','));
  }
  writeFileSync(file(process.argv[3] ?? 'canonical.csv'), output.join('\n')+'\n');
} finally {sim.dispose();}
