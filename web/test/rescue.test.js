// Two-robot continuous rescue macro tests: exported MJCFs, direct/cube righting, causality, and Program API.
import assert from "node:assert/strict";
import { afterEach, test } from "node:test";
import { createProgramRunner } from "../src/program/runner.js";
import { exampleById } from "../src/program/examples.js";
import { programEndpoint } from "../src/program/runtime.js";
import { CONTROL_DEFAULT, RESULT_CANCELLED, RESULT_NO_CONTROL, VectorSim } from "../src/sim/robot.js";
import { mujoco, readJson, readText, sha256 } from "./helpers.js";

const v1Model = readJson("public/robot/model.json");
const v2Model = readJson("public/robot/vector2/model.json");
const activeSims = [];

afterEach(() => {
  while (activeSims.length > 0) activeSims.pop().dispose();
});

async function makeSim(robotDir, sceneFile, opts = {}) {
  const model = robotDir === "vector2" ? v2Model : v1Model;
  const prefix = robotDir === "vector2" ? "public/robot/vector2" : "public/robot";
  const sim = new VectorSim(await mujoco(), {
    xml: readText(`${prefix}/${sceneFile}`),
    values: model.values,
    derived: model.derived,
    camera: model.camera,
    controlLevel: CONTROL_DEFAULT,
    noiseSeed: 1,
    ...opts,
  });
  activeSims.push(sim);
  return sim;
}

function runRescueAction(sim, mode = "auto") {
  assert.equal(sim.rescuePatient(mode), true, `rescuePatient(${mode}) was refused`);
  let peakLeverLiftMm = 0;
  for (let tick = 0; tick < 12000 && sim.actionRunning; tick++) {
    sim.stepAction();
    if (sim.rescueSnapshot().stage === "stage_c_lever") {
      peakLeverLiftMm = Math.max(peakLeverLiftMm, sim.liftHeightMm());
    }
  }
  assert.equal(sim.actionRunning, false, "rescue macro timed out within tick bound");
  return { ...sim.lastAction, peak_lever_lift_mm: peakLeverLiftMm };
}

function withExcludedRobotContacts(xml) {
  const names = [...xml.matchAll(/<body\b[^>]*\bname="([^"]+)"/g)].map((m) => m[1]);
  const pBodies = names.filter((name) => name.startsWith("patient_"));
  const rBodies = names.filter((name) => !name.startsWith("patient_") && name !== "cube" && name !== "dock");
  assert.ok(rBodies.length > 0 && pBodies.length > 0, "expected rescuer and patient bodies");
  const pairs = [];
  for (const rBody of rBodies) {
    for (const pBody of pBodies) {
      pairs.push(`    <exclude body1="${rBody}" body2="${pBody}"/>`);
    }
  }
  const block = `  <contact>\n${pairs.join("\n")}\n  </contact>\n</mujoco>`;
  assert.ok(xml.includes("</mujoco>"), "expected closing </mujoco> tag");
  return xml.replace("</mujoco>", block);
}

function withObstacles(xml, boxesMm) {
  const tags = boxesMm.map(([x, y, z, sx, sy, sz], i) => (
    `    <geom name="obstacle_${i}" type="box" pos="${(x / 1000).toFixed(4)} ${(y / 1000).toFixed(4)} ${(z / 1000).toFixed(4)}" ` +
    `size="${(sx / 2000).toFixed(4)} ${(sy / 2000).toFixed(4)} ${(sz / 2000).toFixed(4)}" rgba="0.5 0.5 0.5 1" contype="1" conaffinity="3"/>`
  ));
  assert.ok(xml.includes("<worldbody>"), "expected opening <worldbody> tag");
  return xml.replace("<worldbody>", `<worldbody>\n${tags.join("\n")}`);
}

function wrapDeg(angleDeg) {
  const rad = (angleDeg * Math.PI) / 180;
  return (Math.atan2(Math.sin(rad), Math.cos(rad)) * 180) / Math.PI;
}

function runHandoffAction(sim, scanIfNeeded = true) {
  assert.equal(sim.handoffRescue(scanIfNeeded), true, "handoffRescue was refused");
  for (let tick = 0; tick < 16000 && sim.actionRunning; tick++) sim.stepAction();
  assert.equal(sim.actionRunning, false, "handoff action timed out within tick bound");
  return { ...sim.lastAction };
}

class ThreadWorker {
  constructor() {
    this.onmessage = null;
    this.onerror = null;
    this.terminated = false;
    this._handle = programEndpoint((message) => {
      const copy = structuredClone(message);
      setImmediate(() => !this.terminated && this.onmessage?.({ data: copy }));
    });
  }
  postMessage(message) {
    const copy = structuredClone(message);
    setImmediate(() => !this.terminated && this._handle(copy));
  }
  terminate() {
    this.terminated = true;
  }
}

async function runProgram(sim, source) {
  const later = () => new Promise((resolve) => setImmediate(resolve));
  const runner = createProgramRunner(sim, () => new ThreadWorker());
  runner.run(source);
  for (let frame = 0; frame < 40000 && runner.running; frame++) {
    runner.advance(24);
    await later();
  }
  assert.equal(runner.running, false, "program exceeded frame budget");
  const view = runner.view();
  return { ...view, prints: view.log.filter((entry) => entry.kind === "print").map((entry) => entry.text) };
}

test("exported rescue scenes match model.json hashes and expose 8 actuators", async () => {
  for (const [dir, model] of [["robot", v1Model], ["robot/vector2", v2Model]]) {
    for (const stem of ["vector-rescue", "vector-rescue-free"]) {
      const xml = readText(`public/${dir}/${stem}.xml`);
      assert.equal(sha256(xml), model.source[`${stem}_sha256`], `${dir}/${stem}.xml hash mismatch`);
    }
  }
  const sim = await makeSim("robot", "vector-rescue.xml");
  assert.equal(sim.hasPatient, true);
  assert.equal(sim.model.nu, 8);
});

test("direct rescue rights sideways patient on both sides", async () => {
  const sim = await makeSim("robot", "vector-rescue.xml");
  for (const side of ["right", "left"]) {
    assert.equal(sim.resetRescue(side, "direct"), true);
    const out = runRescueAction(sim, "direct");
    assert.equal(out.result, "completed");
    assert.equal(out.mode, "direct");
    assert.equal(out.side, side);
    assert.ok(out.start_tilt_deg > 85, `expected sideways start (${out.start_tilt_deg})`);
    assert.ok(out.final_tilt_deg < 5, `expected upright finish on ${side} (${out.final_tilt_deg})`);
    assert.ok(out.peak_lever_lift_mm > 80, `expected Stage C lever lift > 80 mm on ${side} (${out.peak_lever_lift_mm})`);
    assert.equal(out.rescuer_clear, true);
    assert.ok(out.direct_contact_ticks > 0, `expected direct contact on ${side}`);
  }
});

test("cube-assisted rescue rights v1 (both sides) and v2 through all stages", async () => {
  const v1 = await makeSim("robot", "vector-rescue-free.xml");
  for (const side of ["right", "left"]) {
    assert.equal(v1.resetRescue(side, "auto"), true);
    const out = runRescueAction(v1, "auto");
    assert.equal(out.result, "completed");
    assert.equal(out.mode, "cube");
    assert.deepEqual(out.stages, ["stage_a", "stage_b", "stage_c_nav", "stage_c_settle", "stage_c_lever"]);
    assert.ok(out.start_tilt_deg > 85, `expected sideways start (${out.start_tilt_deg})`);
    assert.ok(out.final_tilt_deg < 5, `expected upright finish on ${side} (${out.final_tilt_deg})`);
    assert.ok(out.peak_lever_lift_mm > 80, `expected Stage C lever lift > 80 mm on ${side} (${out.peak_lever_lift_mm})`);
    assert.equal(out.rescuer_clear, true);
    assert.ok(out.direct_contact_ticks > 0, `expected Stage C contact on ${side}`);
    assert.equal(v1.rescueSnapshot().patientUpright, true);
  }
  const v2 = await makeSim("vector2", "vector-rescue-free.xml");
  const out2 = runRescueAction(v2, "auto");
  assert.equal(out2.result, "completed");
  assert.equal(out2.mode, "cube");
  assert.ok(out2.final_tilt_deg < 5, `expected v2 upright finish (${out2.final_tilt_deg})`);
  assert.ok(out2.peak_lever_lift_mm > 80, `expected Stage C lever lift > 80 mm on v2 (${out2.peak_lever_lift_mm})`);
  assert.equal(out2.rescuer_clear, true);
  assert.ok(out2.direct_contact_ticks > 0, "expected Stage C contact on v2");
});

test("excluding rescuer-patient contacts prevents direct righting", async () => {
  const excludedXml = withExcludedRobotContacts(readText("public/robot/vector-rescue.xml"));
  const sim = new VectorSim(await mujoco(), {
    xml: excludedXml,
    values: v1Model.values,
    derived: v1Model.derived,
    camera: v1Model.camera,
    controlLevel: CONTROL_DEFAULT,
    noiseSeed: 1,
  });
  activeSims.push(sim);
  const out = runRescueAction(sim, "direct");
  assert.ok(out.final_tilt_deg > 85, `patient should remain sideways without contact (${out.final_tilt_deg})`);
  assert.equal(out.direct_contact_ticks, 0);
});

test("rescue refuses without control or while busy, and supports cancel and reset", async () => {
  const sim = await makeSim("robot", "vector-rescue.xml");
  assert.equal(sim.setWheelMotors(-200, -200), true);
  for (let i = 0; i < 800 && (sim.hasControl || sim.simTruth().reacting); i++) sim.tick(1);
  assert.equal(sim.hasControl, false, "backing off rear cliff edge should drop control");
  const snapBefore = sim.rescueSnapshot();
  assert.equal(sim.rescuePatient("direct"), false);
  assert.equal(sim.lastAction.result, RESULT_NO_CONTROL);
  assert.equal(sim.rescueSnapshot().stage, snapBefore.stage);

  assert.equal(sim.requestControl(), true);
  assert.equal(sim.resetRescue("right", "direct"), true);
  assert.equal(sim.driveStraight(40, 50), true);
  assert.equal(sim.rescuePatient("direct"), false, "refused while another action is running");
  assert.equal(sim.cancelAction(), true);

  assert.equal(sim.rescuePatient("direct"), true);
  for (let i = 0; i < 20; i++) sim.stepAction();
  assert.equal(sim.cancelAction(), true);
  assert.equal(sim.lastAction.result, RESULT_CANCELLED);
  assert.equal(sim.rescueSnapshot().stage, "cancelled");

  assert.equal(sim.resetRescue("left", "auto"), true);
  const afterReset = sim.rescueSnapshot();
  assert.equal(afterReset.stage, "ready");
  assert.equal(afterReset.side, "left");
  assert.ok(afterReset.patientTiltDeg > 85);
});

test("Program rescue example completes in rescue scene and rescue_patient fails cleanly on single robot", async () => {
  const sim = await makeSim("robot", "vector-rescue-free.xml");
  const run = await runProgram(sim, exampleById("rescue").source);
  assert.equal(run.status, "finished", JSON.stringify(run.log));
  assert.equal(run.prints.length, 2);
  assert.match(run.prints[0], /^right cube completed tilt: [0-4]\.\d° clear: true$/);
  assert.match(run.prints[1], /^left cube completed tilt: [0-4]\.\d° clear: true$/);

  const single = await makeSim("robot", "vector.xml");
  const errRun = await runProgram(single, "await robot.rescue_patient();\n");
  assert.equal(errRun.status, "failed");
  assert.match(errRun.log.at(-1).text, /\?env=rescue/);
});

test("recognizeDistress classifies tipped, upright, v2, partially occluded, wall-occluded, and out-of-FOV poses", async () => {
  const cases = [
    ["robot", "right", [60, -30], 25, [-200, 0], -10],
    ["robot", "left", [40, 20], -35, [-200, 0], 8],
    ["robot", "upright", [50, 10], 40, [-200, 0], 5],
    ["vector2", "right", [55, -15], 15, [-210, 10], -5],
    ["vector2", "upright", [45, 0], -25, [-210, 0], 0],
  ];
  for (const [dir, side, patXy, patYaw, resXy, resYaw] of cases) {
    const sim = await makeSim(dir, "vector-rescue.xml");
    assert.equal(sim.placeRescuePoses({ side, patientXyMm: patXy, frameYawDeg: patYaw, rescuerXyMm: resXy, rescuerYawDeg: resYaw }), true);
    const obs = sim.recognizeDistress();
    assert.equal(obs.detected, true, JSON.stringify({ dir, side, obs }));
    assert.equal(obs.side, side);
    assert.equal(obs.needs_rescue, side === "right" || side === "left");
    assert.ok(Math.hypot(obs.x_mm - patXy[0], obs.y_mm - patXy[1]) < 3.0);
    assert.ok(Math.abs(wrapDeg(obs.frame_yaw_deg - patYaw)) < 2.5);
  }

  const mj = await mujoco();
  const partSim = new VectorSim(mj, {
    xml: withObstacles(readText("public/robot/vector-rescue.xml"), [[10, 28, 40, 20, 20, 40]]),
    values: v1Model.values, derived: v1Model.derived, camera: v1Model.camera, controlLevel: CONTROL_DEFAULT, noiseSeed: 1,
  });
  activeSims.push(partSim);
  assert.equal(partSim.placeRescuePoses({ side: "right", patientXyMm: [50, 0], frameYawDeg: 20, rescuerXyMm: [-210, 0], rescuerYawDeg: 0 }), true);
  const obsPart = partSim.recognizeDistress();
  assert.equal(obsPart.detected, true);
  assert.equal(obsPart.side, "right");
  assert.equal(obsPart.needs_rescue, true);
  assert.ok(Math.hypot(obsPart.x_mm - 50, obsPart.y_mm) < 4.0);

  const wallSim = new VectorSim(mj, {
    xml: withObstacles(readText("public/robot/vector-rescue.xml"), [[-80, 0, 40, 20, 200, 80]]),
    values: v1Model.values, derived: v1Model.derived, camera: v1Model.camera, controlLevel: CONTROL_DEFAULT, noiseSeed: 1,
  });
  activeSims.push(wallSim);
  assert.equal(wallSim.placeRescuePoses({ side: "right", patientXyMm: [50, 0], frameYawDeg: 0, rescuerXyMm: [-200, 0], rescuerYawDeg: 0 }), true);
  const obsWall = wallSim.recognizeDistress();
  assert.equal(obsWall.detected, false);
  assert.equal(obsWall.needs_rescue, false);

  const awaySim = await makeSim("robot", "vector-rescue.xml");
  assert.equal(awaySim.placeRescuePoses({ side: "left", patientXyMm: [50, 0], frameYawDeg: 0, rescuerXyMm: [-160, 0], rescuerYawDeg: 180 }), true);
  const obsAway = awaySim.recognizeDistress();
  assert.equal(obsAway.detected, false);
  assert.equal(obsAway.needs_rescue, false);
});

test("handoffRescue succeeds from held-out quadrants, scans out-of-FOV, ignores upright, and attributes alignment_miss", async () => {
  const heldOut = [
    ["right", [40, -30], 30, [-180, 50], -20],
    ["left", [-30, 40], -40, [170, -60], 150],
    ["right", [-20, -20], 110, [150, 140], -135],
    ["left", [30, 20], -125, [-160, -140], -140],
  ];
  let scanUsed = false;
  for (const [side, patXy, patYaw, resXy, resYaw] of heldOut) {
    const sim = await makeSim("robot", "vector-rescue.xml");
    assert.equal(sim.placeRescuePoses({ side, patientXyMm: patXy, frameYawDeg: patYaw, rescuerXyMm: resXy, rescuerYawDeg: resYaw }), true);
    const out = runHandoffAction(sim, true);
    assert.equal(out.outcome, "succeeded", JSON.stringify(out));
    assert.equal(out.succeeded, true);
    assert.equal(out.attempted_rescue, true);
    assert.equal(out.stage_failure, null);
    assert.ok(out.final_tilt_deg < 5.0);
    assert.equal(out.rescuer_clear, true);
    if (out.scan_steps > 0) scanUsed = true;
  }
  assert.equal(scanUsed, true, "expected at least one out-of-FOV pose to trigger scan");

  const up = await makeSim("robot", "vector-rescue.xml");
  assert.equal(up.placeRescuePoses({ side: "upright", patientXyMm: [50, 0], frameYawDeg: 15, rescuerXyMm: [-190, 0], rescuerYawDeg: 0 }), true);
  const outUp = runHandoffAction(up, true);
  assert.equal(outUp.outcome, "upright_ignored");
  assert.equal(outUp.attempted_rescue, false);
  assert.equal(outUp.succeeded, false);
  assert.equal(outUp.stage_failure, null);
  assert.ok(up.rescueSnapshot().patientTiltDeg < 2.0);

  const excSim = new VectorSim(await mujoco(), {
    xml: withExcludedRobotContacts(readText("public/robot/vector-rescue.xml")),
    values: v1Model.values, derived: v1Model.derived, camera: v1Model.camera, controlLevel: CONTROL_DEFAULT, noiseSeed: 1,
  });
  activeSims.push(excSim);
  assert.equal(excSim.placeRescuePoses({ side: "right", patientXyMm: [0, 0], frameYawDeg: 0, rescuerXyMm: [-200, 0], rescuerYawDeg: 0 }), true);
  const outExc = runHandoffAction(excSim, false);
  assert.equal(outExc.outcome, "failed");
  assert.equal(outExc.attempted_rescue, true);
  assert.equal(outExc.stage_failure, "alignment_miss");
});

test("Program recognize_distress and handoff_rescue complete in rescue scene and fail cleanly on single robot", async () => {
  const sim = await makeSim("robot", "vector-rescue.xml");
  const run = await runProgram(sim, `
    await robot.reset_rescue("upright", "direct");
    const up = await robot.recognize_distress();
    const ig = await robot.handoff_rescue(false);
    await robot.reset_rescue("left", "direct");
    const obs = await robot.recognize_distress();
    const hf = await robot.handoff_rescue(true);
    print("up:", up.side, up.needs_rescue, ig.outcome);
    print("left:", obs.side, obs.needs_rescue, hf.outcome, hf.rescuer_clear);
  `);
  assert.equal(run.status, "finished", JSON.stringify(run.log));
  assert.deepEqual(run.prints, [
    "up: upright false upright_ignored",
    "left: left true succeeded true",
  ]);

  const single = await makeSim("robot", "vector.xml");
  const errRun = await runProgram(single, "await robot.handoff_rescue(true);\n");
  assert.equal(errRun.status, "failed");
  assert.match(errRun.log.at(-1).text, /\?env=rescue/);
});
