// Two-robot distress recognition, pose-invariant righting, and handoff rescue macro.
// Ports simulacrum/rescue.py to browser MuJoCo 4.0.1 WASM while keeping direct and cube modes.

import { cameraPoseInOdom } from "./autonomy.js";
import { pixelOf, rayOf } from "./optics.js";
import { assert, clamp } from "./util.js";

const DEG = Math.PI / 180;
const HALF_PI = Math.PI / 2;
const MM = 0.001;
const RESCUE_DT = 0.005;
const CARRY_RELPOSE_X = 0.0335;
const CARRY_RELPOSE_Z = -0.0125;
const APPROACH_STANDOFF_M = 0.120;
const DOCK_STANDOFF_M = 0.080;
const STAGE_A_MAX_TICKS = Math.round(6.0 / RESCUE_DT);
const STAGE_B_TICKS = Math.round(1.5 / RESCUE_DT);
const WAYPOINT_MAX_TICKS = Math.round(6.0 / RESCUE_DT);
const SETTLE_TICKS = Math.round(0.15 / RESCUE_DT);
const LEVER_TICKS = Math.round(3.8 / RESCUE_DT);
const MAX_SCAN_TURNS = 8;
const SCAN_TURN_MAX_TICKS = 240;
const SCAN_SETTLE_TICKS = SETTLE_TICKS;
const MAX_STAGE_TRANSITIONS = 8;

const KEYPOINT_BODIES = [
  "patient_wheel_fl", "patient_wheel_fr", "patient_wheel_rl",
  "patient_wheel_rr", "patient_head", "patient_lift_fork",
];

const DEFAULT_CAMERA_SPEC = {
  name: "head_cam",
  width_px: 640,
  height_px: 360,
  fx_px: 361.1599,
  fy_px: 356.2424,
  cx_px: 310.661,
  cy_px: 183.827,
  pitch_down_deg: 4.0,
  pitch_down_in_model: true,
  rgb_pitch_up_deg: 0.0,
};

function mulQuat(a, b) {
  return [
    a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
    a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
    a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
    a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
  ];
}

function axisQuat(ax, ay, az, angle) {
  const half = 0.5 * angle;
  const s = Math.sin(half);
  return [Math.cos(half), ax * s, ay * s, az * s];
}

// Quaternion placing patient on right (side=+1) or left (side=-1) side.
export function sidewaysQuat(side) {
  assert(side === 1 || side === -1, "side must be +1 (right) or -1 (left)");
  return mulQuat(axisQuat(0, 0, 1, side * HALF_PI), axisQuat(1, 0, 0, side * HALF_PI));
}

export function patientPoseQuat(side, frameYawRad = 0) {
  assert(side === -1 || side === 0 || side === 1, "side must be -1, 0, or 1");
  if (side === 0) return axisQuat(0, 0, 1, frameYawRad);
  return mulQuat(axisQuat(0, 0, 1, frameYawRad), sidewaysQuat(side));
}

function quatToMat(q) {
  const [w, x, y, z] = q;
  return [
    1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y),
    2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x),
    2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y),
  ];
}

function normalizeSide(side, allowUpright = false) {
  if (side === -1 || side === "left") return -1;
  if (side === 1 || side === "right" || side === undefined || side === null) return 1;
  if (allowUpright && (side === 0 || side === "upright")) return 0;
  throw new Error(`unknown rescue side: ${side}`);
}

function treadDrive(v, wheelRadps, speedMmps) {
  const measured = wheelRadps * v.wheel_front_radius_mm;
  const raw = Math.sign(speedMmps) * v.tread_friction_power_fraction
    + (speedMmps + 0.6 * (speedMmps - measured)) / v.tread_noload_speed_mmps;
  return clamp(raw, -1.0, 1.0);
}

function wrapRad(angle) {
  return Math.atan2(Math.sin(angle), Math.cos(angle));
}

function withMatMulVec(m, o, vec) {
  return [
    m[o] * vec[0] + m[o + 1] * vec[1] + m[o + 2] * vec[2],
    m[o + 3] * vec[0] + m[o + 4] * vec[1] + m[o + 5] * vec[2],
    m[o + 6] * vec[0] + m[o + 7] * vec[1] + m[o + 8] * vec[2],
  ];
}

function transposeMulVec(m, vec) {
  return [
    m[0] * vec[0] + m[3] * vec[1] + m[6] * vec[2],
    m[1] * vec[0] + m[4] * vec[1] + m[7] * vec[2],
    m[2] * vec[0] + m[5] * vec[1] + m[8] * vec[2],
  ];
}

function solve3x3(a, b) {
  const mat = [
    [a[0][0], a[0][1], a[0][2], b[0]],
    [a[1][0], a[1][1], a[1][2], b[1]],
    [a[2][0], a[2][1], a[2][2], b[2]],
  ];
  for (let col = 0; col < 3; col++) {
    let pivot = col;
    for (let row = col + 1; row < 3; row++) {
      if (Math.abs(mat[row][col]) > Math.abs(mat[pivot][col])) pivot = row;
    }
    if (pivot !== col) [mat[col], mat[pivot]] = [mat[pivot], mat[col]];
    const diag = Math.abs(mat[col][col]) > 1e-12 ? mat[col][col] : 1e-12;
    for (let row = col + 1; row < 3; row++) {
      const f = mat[row][col] / diag;
      for (let k = col; k < 4; k++) mat[row][k] -= f * mat[col][k];
    }
  }
  const x2 = mat[2][3] / mat[2][2];
  const x1 = (mat[1][3] - mat[1][2] * x2) / mat[1][1];
  const x0 = (mat[0][3] - mat[0][1] * x1 - mat[0][2] * x2) / mat[0][0];
  return [x0, x1, x2];
}

function canonicalKeypoints(sim) {
  if (sim._cachedPatientKeypoints) return sim._cachedPatientKeypoints;
  const { mujoco, model, d } = sim;
  const id = (kind, name) => mujoco.mj_name2id(model, mujoco.mjtObj[kind].value, name);
  const tmp = new mujoco.MjData(model);
  try {
    const qPat = model.jnt_qposadr[id("mjOBJ_JOINT", "patient_root")];
    const qLift = model.jnt_qposadr[id("mjOBJ_JOINT", "patient_lift_joint")];
    const qWrist = model.jnt_qposadr[id("mjOBJ_JOINT", "patient_wrist_joint")];
    tmp.qpos.set([0, 0, 0, 1, 0, 0, 0], qPat);
    tmp.qpos[qLift] = d.lift_angle_min;
    tmp.qpos[qWrist] = -d.lift_angle_min;
    mujoco.mj_forward(model, tmp);
    const pts = KEYPOINT_BODIES.map((name) => {
      const bid = id("mjOBJ_BODY", name);
      return [tmp.xpos[3 * bid], tmp.xpos[3 * bid + 1], tmp.xpos[3 * bid + 2]];
    });
    sim._cachedPatientKeypoints = pts;
    return pts;
  } finally {
    tmp.delete();
  }
}

function visiblePatientKeypoints(sim, spec) {
  assert(sim._patientBody >= 0, "recognizeDistress requires a two-robot rescue scene");
  if (Math.abs(sim._imu()[1][2]) > 1.2) return { cam: null, obsIdx: [], obsUv: [] };
  const liftMm = sim.liftHeightMm();
  if (liftMm > 38 && liftMm < 62) return { cam: null, obsIdx: [], obsUv: [] };
  const cam = cameraPoseInOdom(sim, spec);
  if (!cam) return { cam: null, obsIdx: [], obsUv: [] };
  const { mujoco, model, data } = sim;
  const obsIdx = [];
  const obsUv = [];
  for (let i = 0; i < KEYPOINT_BODIES.length; i++) {
    const bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY.value, KEYPOINT_BODIES[i]);
    const o = 3 * bid;
    const dVec = [data.xpos[o] - cam.camWorld[0], data.xpos[o + 1] - cam.camWorld[1], data.xpos[o + 2] - cam.camWorld[2]];
    const dist = Math.hypot(dVec[0], dVec[1], dVec[2]);
    if (dist < 0.04 || dist > 0.65) continue;
    const pCam = transposeMulVec(cam.rCamW, dVec);
    const uv = pixelOf(spec, pCam);
    if (!uv || uv[0] < 4 || uv[0] > spec.width_px - 4 || uv[1] < 4 || uv[1] > spec.height_px - 4) continue;
    const hit = mujoco.mj_ray(model, data, cam.camWorld, [dVec[0] / dist, dVec[1] / dist, dVec[2] / dist],
      sim._sceneOnly, true, -1, null, null);
    if (hit >= 0 && hit < dist - 0.015) continue;
    obsIdx.push(i);
    obsUv.push([Math.round(uv[0] * 2) / 2, Math.round(uv[1] * 2) / 2]);
  }
  return { cam, obsIdx, obsUv };
}

function camOdomMatrix(cam) {
  const ax = cam.camToWorld([1, 0, 0]);
  const ay = cam.camToWorld([0, 1, 0]);
  const az = cam.camToWorld([0, 0, 1]);
  return [ax[0], ay[0], az[0], ax[1], ay[1], az[1], ax[2], ay[2], az[2]];
}

function evalYawPnp(spec, camOdomM, rCamOdom, kpObs, obsUv, mats, mSum, sCode, yaw) {
  const rot = quatToMat(patientPoseQuat(sCode, yaw));
  const rotated = kpObs.map((k) => withMatMulVec(rot, 0, k));
  const rhs = [0, 0, 0];
  for (let i = 0; i < mats.length; i++) {
    const diff = [camOdomM[0] - rotated[i][0], camOdomM[1] - rotated[i][1], camOdomM[2] - rotated[i][2]];
    const contrib = withMatMulVec(mats[i], 0, diff);
    rhs[0] += contrib[0];
    rhs[1] += contrib[1];
    rhs[2] += contrib[2];
  }
  const p0 = solve3x3(mSum, rhs);
  let err = 0;
  for (let i = 0; i < rotated.length; i++) {
    const rel = [p0[0] + rotated[i][0] - camOdomM[0], p0[1] + rotated[i][1] - camOdomM[1], p0[2] + rotated[i][2] - camOdomM[2]];
    const uv = pixelOf(spec, transposeMulVec(rCamOdom, rel));
    err += uv ? (uv[0] - obsUv[i][0]) ** 2 + (uv[1] - obsUv[i][1]) ** 2 : 1e9;
  }
  return { err, yaw, p0 };
}

function solvePatientPnp(spec, cam, kpLocal, obsIdx, obsUv) {
  const camOdomM = cam.camOdomMm.map((x) => x * MM);
  const rCamOdom = camOdomMatrix(cam);
  const rays = obsUv.map(([u, v]) => {
    const w = cam.camToWorld(rayOf(spec, u, v, 1));
    const n = Math.hypot(w[0], w[1], w[2]);
    return [w[0] / n, w[1] / n, w[2] / n];
  });
  const mats = rays.map((r) => [
    1 - r[0] * r[0], -r[0] * r[1], -r[0] * r[2],
    -r[1] * r[0], 1 - r[1] * r[1], -r[1] * r[2],
    -r[2] * r[0], -r[2] * r[1], 1 - r[2] * r[2],
  ]);
  const mSum = [[1e-9, 0, 0], [0, 1e-9, 0], [0, 0, 1e-9]];
  for (const m of mats) {
    for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) mSum[r][c] += m[3 * r + c];
  }
  const kpObs = obsIdx.map((idx) => kpLocal[idx]);
  let best = { err: 1e18, label: "upright", x: 0, y: 0, yaw: 0 };
  for (const [label, sCode] of [["upright", 0], ["right", 1], ["left", -1]]) {
    for (let k = 0; k < 36; k++) {
      let yaw = -Math.PI + (2 * Math.PI * k) / 36;
      for (const step of [0.06, 0.02, 0.006, 0.0015]) {
        const cands = [-step, 0, step].map((dy) => evalYawPnp(spec, camOdomM, rCamOdom, kpObs, obsUv, mats, mSum, sCode, yaw + dy));
        cands.sort((a, b) => a.err - b.err);
        yaw = cands[0].yaw;
        if (cands[0].err < best.err) {
          best = { err: cands[0].err, label, x: cands[0].p0[0], y: cands[0].p0[1], yaw: wrapRad(yaw) };
        }
      }
    }
  }
  return {
    rmsePx: Math.sqrt(best.err / obsUv.length),
    sideLabel: best.label,
    xMm: best.x / MM,
    yMm: best.y / MM,
    frameYawDeg: best.yaw / DEG,
  };
}

export function recognizeDistress(sim, spec = null) {
  const camSpec = spec ?? sim.cameraSpec ?? DEFAULT_CAMERA_SPEC;
  const kpLocal = canonicalKeypoints(sim);
  const { cam, obsIdx, obsUv } = visiblePatientKeypoints(sim, camSpec);
  if (!cam || obsIdx.length < 4) {
    return { detected: false, side: null, needs_rescue: false, keypoints: obsIdx.length };
  }
  const solved = solvePatientPnp(camSpec, cam, kpLocal, obsIdx, obsUv);
  if (solved.rmsePx > 6.0) {
    return { detected: false, side: null, needs_rescue: false, keypoints: obsIdx.length, rmse_px: solved.rmsePx };
  }
  const dxMm = solved.xMm - sim.state.x_mm;
  const dyMm = solved.yMm - sim.state.y_mm;
  const c = Math.cos(sim.state.pose_angle_rad), s = Math.sin(sim.state.pose_angle_rad);
  const relX = c * dxMm + s * dyMm;
  const relY = -s * dxMm + c * dyMm;
  const relYaw = wrapRad(solved.frameYawDeg * DEG - sim.state.pose_angle_rad) / DEG;
  const sideLabel = solved.sideLabel;
  const needsRescue = sideLabel === "right" || sideLabel === "left";
  return {
    detected: true,
    side: sideLabel,
    needs_rescue: needsRescue,
    keypoints: obsIdx.length,
    rmse_px: solved.rmsePx,
    x_mm: solved.xMm,
    y_mm: solved.yMm,
    frame_yaw_deg: solved.frameYawDeg,
    rel_x_mm: relX,
    rel_y_mm: relY,
    rel_yaw_deg: relYaw,
  };
}

export class RescueController {
  constructor(sim) {
    assert(sim && sim.mujoco && sim.model, "RescueController needs a VectorSim");
    this.sim = sim;
    const { mujoco, model } = sim;
    const id = (kind, name) => mujoco.mj_name2id(model, mujoco.mjtObj[kind].value, name);
    const req = (kind, name) => {
      const found = id(kind, name);
      assert(found >= 0, `rescue scene missing ${kind} ${name}`);
      return found;
    };
    this._chassis = req("mjOBJ_BODY", "chassis");
    this._patChassis = req("mjOBJ_BODY", "patient_chassis");
    this._forkBody = req("mjOBJ_BODY", "lift_fork");
    this._cubeBody = id("mjOBJ_BODY", "cube");
    this._carryWeld = id("mjOBJ_EQUALITY", "carry_weld");
    this._patForkGeom = req("mjOBJ_GEOM", "patient_lift_fork_geom");
    this._q = {
      root: model.jnt_qposadr[req("mjOBJ_JOINT", "root")],
      head: model.jnt_qposadr[req("mjOBJ_JOINT", "head_joint")],
      lift: model.jnt_qposadr[req("mjOBJ_JOINT", "lift_joint")],
      wrist: model.jnt_qposadr[req("mjOBJ_JOINT", "wrist_joint")],
      patRoot: model.jnt_qposadr[req("mjOBJ_JOINT", "patient_root")],
      patHead: model.jnt_qposadr[req("mjOBJ_JOINT", "patient_head_joint")],
      patLift: model.jnt_qposadr[req("mjOBJ_JOINT", "patient_lift_joint")],
      patWrist: model.jnt_qposadr[req("mjOBJ_JOINT", "patient_wrist_joint")],
      cubeRoot: this._cubeBody >= 0 ? model.jnt_qposadr[req("mjOBJ_JOINT", "cube_root")] : -1,
    };
    this._patWheelQ = ["fl", "fr", "rl", "rr"].map(k => model.jnt_qposadr[req("mjOBJ_JOINT", `patient_wheel_${k}_joint`)]);
    this._dofWheelFl = model.jnt_dofadr[req("mjOBJ_JOINT", "wheel_fl_joint")];
    this._act = {
      left: req("mjOBJ_ACTUATOR", "left_wheel"), right: req("mjOBJ_ACTUATOR", "right_wheel"),
      head: req("mjOBJ_ACTUATOR", "head"), lift: req("mjOBJ_ACTUATOR", "lift"),
      patLeft: req("mjOBJ_ACTUATOR", "patient_left_wheel"), patRight: req("mjOBJ_ACTUATOR", "patient_right_wheel"),
      patHead: req("mjOBJ_ACTUATOR", "patient_head"), patLift: req("mjOBJ_ACTUATOR", "patient_lift"),
    };
    this._geomSets = this._buildGeomSets();
    canonicalKeypoints(sim);
    this.posture = 1;
    this.side = 1;
    this.mode = this._carryWeld >= 0 ? "cube" : "direct";
    this.stage = "ready";
    this.dropTarget = [0, 0, 0.022];
    this.contactPoint = null;
    this.lastContact = { pc: false, rc: false, dc: false, clear: true, point: null };
  }

  _buildGeomSets() {
    const { mujoco, model } = this.sim;
    const cube = new Set(), pf = new Set(), rf = new Set(), pat = new Set(), act = new Set();
    for (let i = 0; i < model.ngeom; i++) {
      const name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM.value, i) ?? "";
      if (name.startsWith("cube_")) cube.add(i);
      else if (name.startsWith("patient_")) {
        pat.add(i);
        if (name.startsWith("patient_lift_fork_geom") || name.startsWith("patient_fork_side_") || name.startsWith("patient_fork_hook_")) pf.add(i);
      } else if (name !== "floor" && name !== "table" && !name.startsWith("obstacle_")) {
        act.add(i);
        if (name.startsWith("lift_fork_geom") || name.startsWith("fork_side_") || name.startsWith("fork_hook_")) rf.add(i);
      }
    }
    return { cube, pf, rf, pat, act };
  }

  _resolveMode(mode) {
    const hasCube = this._carryWeld >= 0 && this._cubeBody >= 0;
    if (mode === "direct") return "direct";
    if (mode === "cube") {
      if (!hasCube) return null;
      return "cube";
    }
    if (mode === "auto" || mode === undefined || mode === null) return hasCube ? "cube" : "direct";
    throw new Error(`unknown rescue mode: ${mode}`);
  }

  patientTiltDeg() {
    const upZ = clamp(this.sim.data.xmat[9 * this._patChassis + 8], -1, 1);
    return Math.acos(upZ) / DEG;
  }

  sampleContacts(hasCube = this.mode === "cube") {
    const { data } = this.sim;
    const { cube, pf, rf, pat, act } = this._geomSets;
    let pc = false, rc = false, dc = false, clear = true, point = null;
    const contacts = data.contact;
    try {
      const ncon = Math.min(data.ncon, contacts.size());
      for (let i = 0; i < ncon; i++) {
        const c = contacts.get(i);
        if (!c) continue;
        try {
          const ga = c.geom1, gb = c.geom2;
          if (cube.has(ga) || cube.has(gb)) {
            const other = cube.has(ga) ? gb : ga;
            if (pf.has(other)) pc = true;
            if (rf.has(other)) {
              rc = true;
              if (point === null) {
                const pos = c.pos;
                point = [pos[0], pos[1], pos[2]];
              }
            }
          }
          if ((act.has(ga) && pat.has(gb)) || (act.has(gb) && pat.has(ga))) {
            dc = true;
            clear = false;
            if ((rf.has(ga) || rf.has(gb)) && !hasCube) rc = true;
            if ((rf.has(ga) || rf.has(gb)) && point === null) {
              const pos = c.pos;
              point = [pos[0], pos[1], pos[2]];
            }
          } else if ((act.has(ga) && cube.has(gb)) || (act.has(gb) && cube.has(ga))) {
            clear = false;
          }
        } finally {
          c.delete?.();
        }
      }
    } finally {
      contacts.delete?.();
    }
    this.contactPoint = point;
    this.lastContact = { pc, rc, dc, clear, point };
    return this.lastContact;
  }

  isRescuerClear() {
    const { data } = this.sim;
    const { act, pat, cube } = this._geomSets;
    const contacts = data.contact;
    try {
      const ncon = Math.min(data.ncon, contacts.size());
      for (let i = 0; i < ncon; i++) {
        const c = contacts.get(i);
        if (!c) continue;
        try {
          const ga = c.geom1, gb = c.geom2;
          if ((act.has(ga) && (pat.has(gb) || cube.has(gb)))
              || (act.has(gb) && (pat.has(ga) || cube.has(ga)))) {
            return false;
          }
        } finally {
          c.delete?.();
        }
      }
      return true;
    } finally {
      contacts.delete?.();
    }
  }

  _poseRobotsRaw(sCode, pxM, pyM, pzM, patYaw, rxM, ryM, resYaw, lift0) {
    const { mujoco, model, data, d } = this.sim;
    const lo = d.lift_angle_min;
    data.qvel.fill(0);
    data.ctrl.fill(0);
    data.qpos.set([pxM, pyM, pzM, ...patientPoseQuat(sCode, patYaw)], this._q.patRoot);
    data.qpos[this._q.patHead] = 0;
    data.qpos[this._q.patLift] = lo;
    data.qpos[this._q.patWrist] = -lo;
    data.ctrl[this._act.patLift] = lo;
    data.qpos.set([rxM, ryM, 0.001, ...axisQuat(0, 0, 1, resYaw)], this._q.root);
    data.qpos[this._q.head] = 0;
    data.qpos[this._q.lift] = lift0;
    data.qpos[this._q.wrist] = -lift0;
    data.ctrl[this._act.lift] = lift0;
    mujoco.mj_forward(model, data);
  }

  _placeCubeAfterReset(resolved) {
    const { mujoco, model, data } = this.sim;
    if (this._q.cubeRoot < 0) return;
    if (resolved === "cube" && this._carryWeld >= 0) {
      const wOff = 3 * this._forkBody, mOff = 9 * this._forkBody, qOff = 4 * this._forkBody;
      const delta = withMatMulVec(data.xmat, mOff, [CARRY_RELPOSE_X, 0, CARRY_RELPOSE_Z]);
      data.qpos.set([
        data.xpos[wOff] + delta[0], data.xpos[wOff + 1] + delta[1], data.xpos[wOff + 2] + delta[2],
        data.xquat[qOff], data.xquat[qOff + 1], data.xquat[qOff + 2], data.xquat[qOff + 3],
      ], this._q.cubeRoot);
      mujoco.mj_forward(model, data);
      data.eq_active[this._carryWeld] = 1;
    } else {
      if (this._carryWeld >= 0) data.eq_active[this._carryWeld] = 0;
      data.qpos.set([0.25, -this.side * 0.25, 0.0225, 1, 0, 0, 0], this._q.cubeRoot);
    }
    mujoco.mj_forward(model, data);
  }

  resetScene({ side = 1, mode = "auto" } = {}) {
    const s = normalizeSide(side, true);
    const resolved = this._resolveMode(mode) ?? "direct";
    const { mujoco, model, data, d } = this.sim;
    const lo = d.lift_angle_min, hi = d.lift_angle_max;
    this.posture = s;
    this.side = s === 0 ? 1 : s;
    this.mode = resolved;
    const pz = s === 0 ? 0.001 : 0.039;
    const lift0 = resolved === "cube" ? hi : lo;
    this._poseRobotsRaw(s, 0, 0, pz, 0, 0, 0, 0, lift0);

    const forkX = data.geom_xpos[3 * this._patForkGeom], forkY = data.geom_xpos[3 * this._patForkGeom + 1];
    const halfDepth = model.geom_size[3 * this._patForkGeom];
    const laneY = forkY + this.side * (0.022 + halfDepth + 0.0005);
    this.dropTarget = [forkX, laneY, 0.022];
    data.qpos.set([forkX - 0.056 - APPROACH_STANDOFF_M, laneY, 0.001, 1, 0, 0, 0], this._q.root);
    mujoco.mj_forward(model, data);

    this._placeCubeAfterReset(resolved);
    this.stage = "ready";
    this.contactPoint = null;
    this.lastContact = { pc: false, rc: false, dc: false, clear: true, point: null };
  }

  placePoses({ side = "right", patientXyMm = [0, 0], frameYawDeg = 0, rescuerXyMm = [-200, 0], rescuerYawDeg = 0, settleTicks = 120 } = {}) {
    const s = normalizeSide(side, true);
    assert(settleTicks >= 0 && settleTicks <= 600, "settle ticks out of range");
    const { mujoco, model, data, d } = this.sim;
    const lo = d.lift_angle_min;
    this.posture = s;
    this.side = s === 0 ? 1 : s;
    this.mode = "direct";
    const pz = s === 0 ? 0.001 : 0.039;
    this._poseRobotsRaw(s, patientXyMm[0] * MM, patientXyMm[1] * MM, pz, frameYawDeg * DEG,
      rescuerXyMm[0] * MM, rescuerXyMm[1] * MM, rescuerYawDeg * DEG, lo);
    this._placeCubeAfterReset("direct");
    const steps = settleTicks * d.substeps;
    for (let i = 0; i < steps; i++) mujoco.mj_step(model, data);
    data.time = 0;
    this.stage = "ready";
    this.contactPoint = null;
    this.lastContact = { pc: false, rc: false, dc: false, clear: true, point: null };
  }

  _buildWaypoints(side, refXLocal, patientXyM = [0, 0], frameYawRad = 0) {
    const c = Math.cos(frameYawRad), s = Math.sin(frameYawRad);
    const toW = (lx, ly) => [patientXyM[0] + c * lx - s * ly, patientXyM[1] + s * lx + c * ly];
    const yaw = 168.7 * DEG * side;
    const targetPt = [refXLocal + 0.025, 0.038 * side];
    const appL = [targetPt[0] - 0.140 * Math.cos(yaw), targetPt[1] - 0.140 * Math.sin(yaw)];
    const dx0 = this.sim.data.xpos[3 * this._chassis] - patientXyM[0];
    const dy0 = this.sim.data.xpos[3 * this._chassis + 1] - patientXyM[1];
    const rxL = c * dx0 + s * dy0;
    const ryL = -s * dx0 + c * dy0;
    const tail = [
      { wp: toW(appL[0] + 0.02, -0.15 * side), yaw: wrapRad(frameYawRad) },
      { wp: toW(appL[0], appL[1]), yaw: wrapRad(frameYawRad + yaw) },
    ];
    if (rxL >= 0.09) return tail;
    if (ryL * side <= 0.06) return [{ wp: toW(rxL, -0.15 * side), yaw: wrapRad(frameYawRad) }, ...tail];
    return [
      { wp: toW(rxL, 0.15 * side), yaw: wrapRad(frameYawRad) },
      { wp: toW(appL[0] + 0.06, 0.15 * side), yaw: wrapRad(frameYawRad) },
      ...tail,
    ];
  }

  startRescue({ mode = "auto", targetPose = null } = {}) {
    const resolved = this._resolveMode(mode);
    if (resolved === null) return null;
    const { d, data } = this.sim;
    let patXyM = [0, 0], frameYawRad = 0;
    if (targetPose !== null) {
      const s = normalizeSide(targetPose.side);
      this.posture = s;
      this.side = s;
      this.mode = resolved;
      patXyM = [targetPose.x_mm * MM, targetPose.y_mm * MM];
      frameYawRad = targetPose.frame_yaw_deg * DEG;
    } else {
      const weldInactive = resolved === "cube" && (this._carryWeld < 0 || data.eq_active[this._carryWeld] === 0);
      if (this.patientTiltDeg() < 15 || this.stage !== "ready" || weldInactive) {
        this.sim.resetRescue(this.side, resolved);
      }
      this.mode = resolved;
    }
    const lo = d.lift_angle_min, hi = d.lift_angle_max;
    const startTilt = this.patientTiltDeg();
    const ctx = {
      controller: this, mode: "rescue", rescueMode: resolved, side: this.side, prevLevel: this.sim.controlLevel,
      stage: resolved === "cube" ? "stage_a" : "stage_c_nav", stages: [], subPhase: resolved === "cube" ? "approach" : "to_wp",
      patientXyM: patXyM, frameYawRad, stageTicks: 0, releasedAtS: null, wpIndex: 0,
      waypoints: resolved === "cube" ? null : this._buildWaypoints(this.side, 0.0113, patXyM, frameYawRad),
      patLiftHold: lo, leverHitS: null, startTiltDeg: startTilt, closestTiltDeg: startTilt, peakLeverLiftMm: 0,
      directTicks: 0, forkCubeTicks: 0, deadlineTick: this.sim.tickCount + Math.round(45 / this.sim.dt),
      liftLo: lo, liftHi: hi, isHandoff: false, scanIfNeeded: false, scanSteps: 0, spec: null, detection: null,
    };
    this.stage = ctx.stage;
    return ctx;
  }

  startHandoff({ scanIfNeeded = true, spec = null } = {}) {
    const { d } = this.sim;
    const lo = d.lift_angle_min, hi = d.lift_angle_max;
    const startTilt = this.patientTiltDeg();
    const ctx = {
      controller: this, mode: "rescue", rescueMode: "direct", side: this.side, prevLevel: this.sim.controlLevel,
      stage: "scan_check", stages: [], subPhase: "to_wp",
      patientXyM: [0, 0], frameYawRad: 0, stageTicks: 0, releasedAtS: null, wpIndex: 0, waypoints: null,
      patLiftHold: lo, leverHitS: null, startTiltDeg: startTilt, closestTiltDeg: startTilt, peakLeverLiftMm: 0,
      directTicks: 0, forkCubeTicks: 0, deadlineTick: this.sim.tickCount + Math.round(55 / this.sim.dt),
      liftLo: lo, liftHi: hi, isHandoff: true, scanIfNeeded: Boolean(scanIfNeeded), scanSteps: 0,
      scanTurnedRad: 0, scanLastYaw: this._rescuerYaw(), spec, detection: null,
    };
    this.stage = ctx.stage;
    return ctx;
  }

  _rescuerYaw() {
    const m = this.sim.data.xmat, o = 9 * this._chassis;
    return Math.atan2(m[o + 3], m[o]);
  }

  _stepScanCheck(ctx) {
    const obs = recognizeDistress(this.sim, ctx.spec);
    if (!obs.detected) {
      if (ctx.scanIfNeeded && ctx.scanSteps < MAX_SCAN_TURNS) {
        ctx.scanSteps += 1;
        ctx.scanTurnedRad = 0;
        ctx.scanLastYaw = this._rescuerYaw();
        ctx.stage = "scan_turn";
        ctx.stageTicks = 0;
        return { transition: true };
      }
      this.stage = "done";
      this.sim._rescueCtrl = null;
      return {
        done: true, running: false, result: "completed", outcome: "not_detected",
        succeeded: false, attempted_rescue: false, stage_failure: "recognition_missed",
        scan_steps: ctx.scanSteps, detection: obs, rescue: null,
      };
    }
    if (!obs.needs_rescue || (obs.side !== "right" && obs.side !== "left")) {
      this.stage = "done";
      this.sim._rescueCtrl = null;
      return {
        done: true, running: false, result: "completed", outcome: "upright_ignored",
        succeeded: false, attempted_rescue: false, stage_failure: null,
        scan_steps: ctx.scanSteps, detection: obs, rescue: null,
      };
    }
    const side = normalizeSide(obs.side);
    this.side = side;
    this.posture = side;
    this.mode = "direct";
    ctx.side = side;
    ctx.patientXyM = [obs.x_mm * MM, obs.y_mm * MM];
    ctx.frameYawRad = obs.frame_yaw_deg * DEG;
    ctx.detection = obs;
    ctx.waypoints = this._buildWaypoints(side, 0.0113, ctx.patientXyM, ctx.frameYawRad);
    ctx.wpIndex = 0;
    ctx.subPhase = "to_wp";
    ctx.stageTicks = 0;
    ctx.stage = "stage_c_nav";
    return { transition: true };
  }

  _stepScanTurn(ctx) {
    const curYaw = this._rescuerYaw();
    ctx.scanTurnedRad += Math.abs(wrapRad(curYaw - ctx.scanLastYaw));
    ctx.scanLastYaw = curYaw;
    if (ctx.scanTurnedRad >= 45 * DEG || ctx.stageTicks >= SCAN_TURN_MAX_TICKS) {
      ctx.stage = "scan_settle";
      ctx.stageTicks = 0;
      return true;
    }
    this.sim._rescueCtrl = { left: -0.38, right: 0.38, lift: ctx.liftLo, patientLift: ctx.liftLo };
    ctx.stageTicks += 1;
    return false;
  }

  _stepScanSettle(ctx) {
    if (ctx.stageTicks >= SCAN_SETTLE_TICKS) {
      ctx.stage = "scan_check";
      ctx.stageTicks = 0;
      return true;
    }
    this.sim._rescueCtrl = { left: 0, right: 0, lift: ctx.liftLo, patientLift: ctx.liftLo };
    ctx.stageTicks += 1;
    return false;
  }

  _stepStageA(ctx) {
    const { data, v } = this.sim;
    if (ctx.stageTicks >= STAGE_A_MAX_TICKS) {
      ctx.stages.push("stage_a");
      ctx.stage = "stage_b";
      ctx.stageTicks = 0;
      ctx.subPhase = "ramp";
      ctx.patStartS = data.time;
      return true;
    }
    const cx = data.xpos[3 * this._chassis];
    const stopX = this.dropTarget[0] - 0.0555;
    const reverseX = stopX - DOCK_STANDOFF_M;
    if (ctx.subPhase === "approach" && cx >= stopX) ctx.subPhase = "lower";
    if (ctx.subPhase === "lower" && data.qpos[this._q.lift] <= 0) {
      if (ctx.releasedAtS === null) {
        data.eq_active[this._carryWeld] = 0;
        ctx.releasedAtS = data.time;
      }
      if (data.time - ctx.releasedAtS >= 0.15) ctx.subPhase = "reverse";
    }
    if (ctx.subPhase === "reverse" && cx <= reverseX) {
      ctx.stages.push("stage_a");
      ctx.stage = "stage_b";
      ctx.stageTicks = 0;
      ctx.subPhase = "ramp";
      ctx.patStartS = data.time;
      return true;
    }
    const spd = ctx.subPhase === "approach" ? 40 : (ctx.subPhase === "lower" ? 0 : -40);
    const drv = treadDrive(v, data.qvel[this._dofWheelFl], spd);
    const lift = ctx.subPhase === "approach" ? ctx.liftHi : (ctx.subPhase === "lower" ? 0 : ctx.liftLo);
    this.sim._rescueCtrl = { left: drv, right: drv, lift, patientLift: ctx.liftLo };
    ctx.stageTicks += 1;
    return false;
  }

  _stepStageB(ctx) {
    const { data } = this.sim;
    if (ctx.stageTicks >= STAGE_B_TICKS) {
      ctx.patLiftHold = ctx.liftLo + clamp((data.time - ctx.patStartS) / 0.5, 0, 1) * (15 * DEG);
      const dx = data.xpos[3 * this._cubeBody] - ctx.patientXyM[0];
      const dy = data.xpos[3 * this._cubeBody + 1] - ctx.patientXyM[1];
      const refX = Math.cos(ctx.frameYawRad) * dx + Math.sin(ctx.frameYawRad) * dy;
      ctx.waypoints = this._buildWaypoints(ctx.side, refX, ctx.patientXyM, ctx.frameYawRad);
      ctx.stages.push("stage_b");
      ctx.stage = "stage_c_nav";
      ctx.subPhase = "to_wp";
      ctx.wpIndex = 0;
      ctx.stageTicks = 0;
      return true;
    }
    const ramp = clamp((data.time - ctx.patStartS) / 0.5, 0, 1);
    const patLift = ctx.liftLo + (15 * DEG) * ramp;
    ctx.patLiftHold = patLift;
    this.sim._rescueCtrl = { left: 0, right: 0, lift: ctx.liftLo, patientLift: patLift };
    ctx.stageTicks += 1;
    return false;
  }

  _stepStageCNav(ctx) {
    const { data } = this.sim;
    const liftH0 = ctx.liftLo + 0.23 * (ctx.liftHi - ctx.liftLo);
    if (ctx.wpIndex >= ctx.waypoints.length) {
      ctx.stages.push("stage_c_nav");
      ctx.stage = "stage_c_settle";
      ctx.stageTicks = 0;
      return true;
    }
    const goal = ctx.waypoints[ctx.wpIndex];
    if (ctx.stageTicks >= WAYPOINT_MAX_TICKS) {
      if (ctx.subPhase === "to_wp") {
        ctx.subPhase = "align";
        ctx.stageTicks = 0;
      } else {
        ctx.wpIndex += 1;
        ctx.subPhase = "to_wp";
        ctx.stageTicks = 0;
      }
      return true;
    }
    const cyaw = this._rescuerYaw();
    let vCmd = 0, wCmd = 0;
    if (ctx.subPhase === "to_wp") {
      const dx = goal.wp[0] - data.xpos[3 * this._chassis], dy = goal.wp[1] - data.xpos[3 * this._chassis + 1];
      const dist = Math.hypot(dx, dy);
      if (dist <= 0.003) {
        ctx.subPhase = "align";
        ctx.stageTicks = 0;
        return true;
      }
      const err = wrapRad(Math.atan2(dy, dx) - cyaw);
      const turnOnly = Math.abs(err) > 10 * DEG;
      vCmd = turnOnly ? 0 : clamp(3.5 * dist + 0.22, 0.22, 0.55);
      wCmd = turnOnly ? clamp(2.2 * err + 0.18 * Math.sign(err), -0.65, 0.65) : clamp(1.8 * err, -0.35, 0.35);
    } else {
      const err = wrapRad(goal.yaw - cyaw);
      if (Math.abs(err) <= 1.5 * DEG) {
        ctx.wpIndex += 1;
        ctx.subPhase = "to_wp";
        ctx.stageTicks = 0;
        return true;
      }
      wCmd = clamp(2.0 * err + 0.18 * Math.sign(err), -0.6, 0.6);
    }
    this.sim._rescueCtrl = {
      left: clamp(vCmd - wCmd, -1, 1), right: clamp(vCmd + wCmd, -1, 1),
      lift: liftH0, patientLift: ctx.patLiftHold,
    };
    ctx.stageTicks += 1;
    return false;
  }

  _stepStageCLever(ctx) {
    const { data } = this.sim;
    const tilt = this.patientTiltDeg();
    ctx.closestTiltDeg = Math.min(ctx.closestTiltDeg, tilt);
    ctx.peakLeverLiftMm = Math.max(ctx.peakLeverLiftMm ?? 0, this.sim.liftHeightMm());
    if (ctx.stageTicks > 0) {
      const { rc, dc } = this.lastContact;
      const prevT = data.time - ctx.leverStartS;
      if (ctx.leverHitS === null && (rc || dc)) ctx.leverHitS = prevT;
      if (dc) ctx.directTicks += 1;
      if (rc) ctx.forkCubeTicks += 1;
    }
    if (ctx.stageTicks >= LEVER_TICKS) {
      ctx.stages.push("stage_c_lever");
      ctx.stage = "done";
      this.stage = "done";
      this.sim._rescueCtrl = null;
      const clear = this.isRescuerClear();
      const res = {
        done: true, result: "completed", mode: ctx.rescueMode,
        side: ctx.side === 1 ? "right" : "left", stages: ctx.stages.slice(),
        start_tilt_deg: Number(ctx.startTiltDeg.toFixed(3)),
        final_tilt_deg: Number(tilt.toFixed(3)),
        closest_tilt_deg: Number(ctx.closestTiltDeg.toFixed(3)),
        peak_lever_lift_mm: Number(ctx.peakLeverLiftMm.toFixed(3)),
        rescuer_clear: clear,
        direct_contact_ticks: ctx.directTicks, fork_cube_ticks: ctx.forkCubeTicks,
      };
      if (!ctx.isHandoff) return res;
      const ok = res.final_tilt_deg < 10 && clear;
      const failure = ok ? null : (res.direct_contact_ticks === 0 ? "alignment_miss" : "righting_failed");
      return {
        ...res, outcome: ok ? "succeeded" : "failed", succeeded: ok, attempted_rescue: true,
        stage_failure: failure, scan_steps: ctx.scanSteps, detection: ctx.detection, rescue: res,
      };
    }
    const t = data.time - ctx.leverStartS;
    const elapsed = ctx.leverHitS !== null ? t - ctx.leverHitS : (t > 1.1 ? Math.max(-1, t - 1.1) : -1);
    const rise = clamp((elapsed - 0.09) / 0.23, 0, 1);
    const lower = clamp((elapsed - 0.09 - 0.75 - 1.0) / 0.45, 0, 1);
    const lift = ctx.liftLo + (ctx.liftHi - ctx.liftLo) * (0.23 + 0.77 * rise) * (1 - lower);
    const drv = elapsed < 0.84 ? 0.92 : (elapsed < 1.64 ? -0.50 : 0);
    this.sim._rescueCtrl = { left: drv, right: drv, lift, patientLift: ctx.patLiftHold };
    ctx.stageTicks += 1;
    return null;
  }

  step(ctx) {
    assert(ctx && ctx.mode === "rescue", "invalid rescue context");
    for (let iter = 0; iter < MAX_STAGE_TRANSITIONS; iter++) {
      this.stage = ctx.stage;
      if (ctx.stage === "scan_check") {
        const res = this._stepScanCheck(ctx);
        if (!res.transition) return res;
      } else if (ctx.stage === "scan_turn") {
        if (!this._stepScanTurn(ctx)) return { running: true };
      } else if (ctx.stage === "scan_settle") {
        if (!this._stepScanSettle(ctx)) return { running: true };
      } else if (ctx.stage === "stage_a") {
        if (!this._stepStageA(ctx)) return { running: true };
      } else if (ctx.stage === "stage_b") {
        if (!this._stepStageB(ctx)) return { running: true };
      } else if (ctx.stage === "stage_c_nav") {
        if (!this._stepStageCNav(ctx)) return { running: true };
      } else if (ctx.stage === "stage_c_settle") {
        if (ctx.stageTicks >= SETTLE_TICKS) {
          ctx.stages.push("stage_c_settle");
          ctx.stage = "stage_c_lever";
          ctx.stageTicks = 0;
          ctx.leverStartS = this.sim.data.time;
        } else {
          const liftH0 = ctx.liftLo + 0.23 * (ctx.liftHi - ctx.liftLo);
          this.sim._rescueCtrl = { left: 0, right: 0, lift: liftH0, patientLift: ctx.patLiftHold };
          ctx.stageTicks += 1;
          return { running: true };
        }
      } else if (ctx.stage === "stage_c_lever") {
        const res = this._stepStageCLever(ctx);
        if (res && res.done) return { running: false, ...res };
        return { running: true };
      }
    }
    throw new Error(`rescue state machine exceeded ${MAX_STAGE_TRANSITIONS} transitions in one tick`);
  }

  restoreControlLevel(ctx) {
    this.sim._rescueCtrl = null;
    if (ctx && ctx.prevLevel !== undefined) this.sim.controlLevel = ctx.prevLevel;
    if (this.stage !== "ready" && this.stage !== "done") this.stage = "cancelled";
  }

  patientWheelAnglesRad() {
    const qpos = this.sim.data.qpos;
    return this._patWheelQ.map(adr => qpos[adr]);
  }

  patientHeadAngleRad() {
    return this.sim.data.qpos[this._q.patHead];
  }

  patientLiftAngleRad() {
    return this.sim.data.qpos[this._q.patLift];
  }

  snapshot() {
    const { data } = this.sim;
    const tilt = this.patientTiltDeg();
    const o = 3 * this._patChassis, m = 9 * this._patChassis;
    return {
      hasPatient: true,
      active: this.sim._rescueCtrl !== null,
      side: this.posture === 0 ? "upright" : (this.side === 1 ? "right" : "left"),
      mode: this.mode,
      hasCube: this._carryWeld >= 0 && this._cubeBody >= 0,
      stage: this.stage,
      patientTiltDeg: tilt,
      patientUpright: tilt < 10,
      rescuerClear: this.lastContact.clear,
      patientPosMm: [data.xpos[o] / MM, data.xpos[o + 1] / MM, data.xpos[o + 2] / MM],
      patientYawDeg: Math.atan2(data.xmat[m + 3], data.xmat[m]) / DEG,
      cubePosMm: this._cubeBody >= 0
        ? [data.xpos[3 * this._cubeBody] / MM, data.xpos[3 * this._cubeBody + 1] / MM, data.xpos[3 * this._cubeBody + 2] / MM]
        : null,
      contactPoint: this.contactPoint ? this.contactPoint.slice() : null,
    };
  }
}
