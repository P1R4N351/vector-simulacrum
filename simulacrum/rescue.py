"""Two-robot distress recognition, pose-invariant lift-assisted righting, and handoff rescue."""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np

from . import autonomy, mjcf, params, robot

DEG = math.pi / 180.0
HALF_PI = 0.5 * math.pi
MM = 0.001
RESCUE_DT = 0.005
CARRY_RELPOSE = (0.0335, 0.0, -0.0125)
APPROACH_STANDOFF_M = 0.120
DOCK_STANDOFF_M = 0.080
STAGE_A_MAX_TICKS = int(round(6.0 / RESCUE_DT))
STAGE_B_TICKS = int(round(1.5 / RESCUE_DT))
WAYPOINT_MAX_TICKS = int(round(6.0 / RESCUE_DT))
SETTLE_TICKS = int(round(0.15 / RESCUE_DT))
LEVER_TICKS = int(round(3.8 / RESCUE_DT))
MAX_STAGE_TRANSITIONS = 8
MAX_SCAN_TURNS = 8
KEYPOINT_BODIES = (
    "patient_wheel_fl", "patient_wheel_fr", "patient_wheel_rl",
    "patient_wheel_rr", "patient_head", "patient_lift_fork",
)


def _clamp(value: float, low: float, high: float) -> float:
    assert low <= high, "invalid clamp bounds"
    return min(max(value, low), high)


def _wrap(angle: float) -> float:
    assert math.isfinite(angle), "angle must be finite"
    return math.atan2(math.sin(angle), math.cos(angle))


def _mul_quat(a: Sequence[float], b: Sequence[float]) -> Tuple[float, float, float, float]:
    return (
        a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
        a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
        a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
        a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
    )


def _axis_quat(ax: float, ay: float, az: float, angle: float) -> Tuple[float, float, float, float]:
    half = 0.5 * angle
    s = math.sin(half)
    return (math.cos(half), ax * s, ay * s, az * s)


def sideways_quat(side: int, frame_yaw_rad: float = 0.0) -> Tuple[float, float, float, float]:
    """Return quaternion placing patient on right (+1), left (-1), or upright (0) at frame_yaw_rad."""
    assert side in (-1, 0, 1) and math.isfinite(frame_yaw_rad), "side must be -1, 0, or 1"
    if side == 0:
        return _axis_quat(0.0, 0.0, 1.0, frame_yaw_rad)
    base = _mul_quat(_axis_quat(0.0, 0.0, 1.0, side * HALF_PI), _axis_quat(1.0, 0.0, 0.0, side * HALF_PI))
    return _mul_quat(_axis_quat(0.0, 0.0, 1.0, frame_yaw_rad), base)


def _quat_to_mat(q: Sequence[float]) -> np.ndarray:
    w, x, y, z = q
    return np.array([
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y)],
        [2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)],
        [2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)],
    ], dtype=float)


def _normalize_side(side: Any, allow_upright: bool = False) -> int:
    if side in (-1, "left"):
        return -1
    if side in (1, "right", None):
        return 1
    if allow_upright and side in (0, "upright"):
        return 0
    raise ValueError(f"unknown rescue side: {side!r}")


def _tread_drive(v: Dict[str, Any], wheel_radps: float, speed_mmps: float) -> float:
    measured = wheel_radps * float(v["wheel_front_radius_mm"])
    sign = 1.0 if speed_mmps > 0.0 else (-1.0 if speed_mmps < 0.0 else 0.0)
    raw = (sign * float(v["tread_friction_power_fraction"])
           + (speed_mmps + 0.6 * (speed_mmps - measured)) / float(v["tread_noload_speed_mmps"]))
    return _clamp(raw, -1.0, 1.0)


def _canonical_keypoints(sim: Any) -> np.ndarray:
    """Compute canonical patient-frame 3D keypoint coordinates (m) at lowered rest pose."""
    cached = getattr(sim, "_cached_patient_keypoints", None)
    if cached is not None:
        return cached
    import mujoco
    tmp = mujoco.MjData(sim.model)
    q_pat = int(sim.model.jnt_qposadr[mujoco.mj_name2id(sim.model, mujoco.mjtObj.mjOBJ_JOINT, "patient_root")])
    q_lift = int(sim.model.jnt_qposadr[mujoco.mj_name2id(sim.model, mujoco.mjtObj.mjOBJ_JOINT, "patient_lift_joint")])
    q_wrist = int(sim.model.jnt_qposadr[mujoco.mj_name2id(sim.model, mujoco.mjtObj.mjOBJ_JOINT, "patient_wrist_joint")])
    tmp.qpos[q_pat:q_pat + 7] = [0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0]
    tmp.qpos[q_lift] = float(sim.d["lift_angle_min"])
    tmp.qpos[q_wrist] = -float(sim.d["lift_angle_min"])
    mujoco.mj_forward(sim.model, tmp)
    pts = np.array([tmp.xpos[mujoco.mj_name2id(sim.model, mujoco.mjtObj.mjOBJ_BODY, n)].copy()
                    for n in KEYPOINT_BODIES], dtype=float)
    assert pts.shape == (len(KEYPOINT_BODIES), 3), "unexpected keypoint shape"
    sim._cached_patient_keypoints = pts
    return pts


def _visible_patient_keypoints(sim: Any, spec: Dict[str, Any]) -> Tuple[Optional[Dict[str, Any]], List[int], List[Tuple[float, float]]]:
    """Project companion keypoints into rescuer head_cam with FOV and ray-occlusion checks."""
    import mujoco
    assert sim._patient_body >= 0, "recognize_distress requires a two-robot rescue scene"
    if abs(float(sim._imu()[1][2])) > 1.2 or 38.0 < sim.lift_height_mm() < 62.0:
        return None, [], []
    chassis_id = mujoco.mj_name2id(sim.model, mujoco.mjtObj.mjOBJ_BODY, "chassis")
    cam = autonomy._camera_pose_odom(sim, chassis_id, spec)
    if cam is None:
        return None, [], []
    obs_idx, obs_uv = [], []
    geomid = np.zeros(1, dtype=np.int32)
    for idx, name in enumerate(KEYPOINT_BODIES):
        bid = mujoco.mj_name2id(sim.model, mujoco.mjtObj.mjOBJ_BODY, name)
        d_vec = sim.data.xpos[bid] - cam["world"]
        dist = float(np.linalg.norm(d_vec))
        if not 0.04 <= dist <= 0.65:
            continue
        uv = autonomy.pixel_of(spec, cam["r_cam_w"].T @ d_vec)
        if uv is None or uv[0] < 4.0 or uv[0] > spec["width_px"] - 4.0 or uv[1] < 4.0 or uv[1] > spec["height_px"] - 4.0:
            continue
        hit = float(mujoco.mj_ray(sim.model, sim.data, cam["world"], d_vec / dist, sim._scene_only, 1, -1, geomid))
        if hit >= 0.0 and hit < dist - 0.015:
            continue
        obs_idx.append(idx)
        obs_uv.append((round(uv[0] * 2.0) * 0.5, round(uv[1] * 2.0) * 0.5))
    return cam, obs_idx, obs_uv


def _eval_yaw_pnp(spec: Dict[str, Any], cam: Dict[str, Any], kp_obs: np.ndarray,
                  obs_uv: Sequence[Tuple[float, float]], mats: Sequence[np.ndarray],
                  m_sum: np.ndarray, s_code: int, yaw: float) -> Tuple[float, float, np.ndarray]:
    rot = _quat_to_mat(sideways_quat(s_code, yaw))
    cam_odom = np.asarray(cam["odom_mm"], dtype=float) * MM
    r_cam_odom = cam["r_cam_odom"]
    rhs = sum(p_mat @ (cam_odom - r_i) for p_mat, r_i in zip(mats, kp_obs @ rot.T))
    p0 = np.linalg.solve(m_sum, rhs)
    pts_odom = p0[None, :] + kp_obs @ rot.T
    err = 0.0
    for p_i, (uo, vo) in zip(pts_odom, obs_uv):
        uv = autonomy.pixel_of(spec, r_cam_odom.T @ (p_i - cam_odom))
        err += 1e9 if uv is None else (uv[0] - uo) ** 2 + (uv[1] - vo) ** 2
    return err, yaw, p0


def _solve_patient_pnp(spec: Dict[str, Any], cam: Dict[str, Any], kp_local: np.ndarray,
                       obs_idx: Sequence[int], obs_uv: Sequence[Tuple[float, float]]) -> Tuple[float, str, float, float, float]:
    """Estimate (rmse_px, posture_label, x_mm, y_mm, frame_yaw_deg) via 3-hypothesis ray PnP."""
    assert len(obs_idx) >= 4 and len(obs_idx) == len(obs_uv), "need at least 4 keypoints for PnP"
    rays = [cam["r_cam_odom"] @ autonomy.ray_of(spec, u, v_px, 1.0) for u, v_px in obs_uv]
    unit_rays = [r / np.linalg.norm(r) for r in rays]
    mats = [np.eye(3) - np.outer(rw, rw) for rw in unit_rays]
    m_sum = sum(mats) + 1e-9 * np.eye(3)
    kp_obs = kp_local[list(obs_idx)]
    best = (1e18, "upright", 0.0, 0.0, 0.0)
    for label, s_code in (("upright", 0), ("right", 1), ("left", -1)):
        for k in range(36):
            yaw = -math.pi + 2.0 * math.pi * k / 36.0
            for step in (0.06, 0.02, 0.006, 0.0015):
                cands = [_eval_yaw_pnp(spec, cam, kp_obs, obs_uv, mats, m_sum, s_code, yaw + dy)
                         for dy in (-step, 0.0, step)]
                cands.sort(key=lambda item: item[0])
                yaw = cands[0][1]
                if cands[0][0] < best[0]:
                    p0 = cands[0][2]
                    best = (cands[0][0], label, float(p0[0]), float(p0[1]), _wrap(yaw))
    rmse = math.sqrt(best[0] / len(obs_uv))
    return rmse, best[1], best[2] / MM, best[3] / MM, math.degrees(best[4])


def recognize_distress(sim: Any, spec: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
    """Detect companion posture ('upright'|'right'|'left') and pose solely from rescuer head_cam."""
    cam_spec = spec or autonomy.load_camera_spec(values=sim.v)
    assert cam_spec["width_px"] > 0 and cam_spec["height_px"] > 0, "invalid camera spec"
    cam, obs_idx, obs_uv = _visible_patient_keypoints(sim, cam_spec)
    kp_local = _canonical_keypoints(sim)
    if cam is None or len(obs_idx) < 4:
        return {"detected": False, "side": None, "needs_rescue": False, "keypoints": len(obs_idx)}
    rmse_px, side_label, px_mm, py_mm, yaw_deg = _solve_patient_pnp(cam_spec, cam, kp_local, obs_idx, obs_uv)
    if rmse_px > 6.0:
        return {"detected": False, "side": None, "needs_rescue": False, "keypoints": len(obs_idx), "rmse_px": rmse_px}
    dx_mm, dy_mm = px_mm - sim.state.x_mm, py_mm - sim.state.y_mm
    c, s = math.cos(sim.state.pose_angle_rad), math.sin(sim.state.pose_angle_rad)
    rel_x, rel_y = c * dx_mm + s * dy_mm, -s * dx_mm + c * dy_mm
    rel_yaw = math.degrees(_wrap(math.radians(yaw_deg) - sim.state.pose_angle_rad))
    needs_rescue = side_label in ("right", "left")
    return {
        "detected": True, "side": side_label, "needs_rescue": needs_rescue,
        "keypoints": len(obs_idx), "rmse_px": float(rmse_px),
        "x_mm": float(px_mm), "y_mm": float(py_mm), "frame_yaw_deg": float(yaw_deg),
        "rel_x_mm": float(rel_x), "rel_y_mm": float(rel_y), "rel_yaw_deg": float(rel_yaw),
    }


@dataclass
class _RescueCtx:
    rescue_mode: str
    side: int
    prev_level: str
    stage: str
    sub_phase: str
    patient_xy_m: Tuple[float, float]
    frame_yaw_rad: float
    waypoints: Optional[List[Tuple[Tuple[float, float], float]]]
    pat_lift_hold: float
    start_tilt_deg: float
    closest_tilt_deg: float
    lift_lo: float
    lift_hi: float
    deadline_tick: int
    stages: List[str] = field(default_factory=list)
    stage_ticks: int = 0
    released_at_s: Optional[float] = None
    pat_start_s: float = 0.0
    wp_index: int = 0
    lever_start_s: float = 0.0
    lever_hit_s: Optional[float] = None
    direct_ticks: int = 0
    fork_cube_ticks: int = 0


def _index_rescue_ids(sim: Any) -> Dict[str, Any]:
    """Look up two-robot body, joint, DOF, equality, and actuator indices."""
    import mujoco
    m = sim.model
    req = lambda kind, name: mujoco.mj_name2id(m, getattr(mujoco.mjtObj, kind), name)
    ids = {
        "chassis": req("mjOBJ_BODY", "chassis"), "pat_chassis": req("mjOBJ_BODY", "patient_chassis"),
        "fork_body": req("mjOBJ_BODY", "lift_fork"), "cube_body": req("mjOBJ_BODY", "cube"),
        "carry_weld": req("mjOBJ_EQUALITY", "carry_weld"), "pat_fork_geom": req("mjOBJ_GEOM", "patient_lift_fork_geom"),
        "wheel_fl_dof": int(m.jnt_dofadr[req("mjOBJ_JOINT", "wheel_fl_joint")]),
    }
    assert ids["chassis"] >= 0 and ids["pat_chassis"] >= 0 and ids["pat_fork_geom"] >= 0, "missing rescue bodies"
    jmap = {
        "root": "root", "head": "head_joint", "lift": "lift_joint", "wrist": "wrist_joint",
        "pat_root": "patient_root", "pat_head": "patient_head_joint",
        "pat_lift": "patient_lift_joint", "pat_wrist": "patient_wrist_joint",
    }
    ids["q"] = {k: int(m.jnt_qposadr[req("mjOBJ_JOINT", n)]) for k, n in jmap.items()}
    ids["q"]["cube_root"] = int(m.jnt_qposadr[req("mjOBJ_JOINT", "cube_root")]) if ids["cube_body"] >= 0 else -1
    ids["pat_lift_act"] = req("mjOBJ_ACTUATOR", "patient_lift")
    ids["lift_act"] = req("mjOBJ_ACTUATOR", "lift")
    assert ids["pat_lift_act"] >= 0 and ids["lift_act"] >= 0, "missing lift actuators"
    return ids


def _build_geom_sets(sim: Any) -> Dict[str, set]:
    """Partition model geoms into cube, rescuer, rescuer fork, patient, and patient fork sets."""
    import mujoco
    assert sim.model.ngeom > 0, "empty model geometry"
    cube, pf, rf, pat, act = set(), set(), set(), set(), set()
    for i in range(int(sim.model.ngeom)):
        name = mujoco.mj_id2name(sim.model, mujoco.mjtObj.mjOBJ_GEOM, i) or ""
        if name.startswith("cube_"):
            cube.add(i)
        elif name.startswith("patient_"):
            pat.add(i)
            if name.startswith(("patient_lift_fork_geom", "patient_fork_side_", "patient_fork_hook_", "patient_fork_hull_")):
                pf.add(i)
        elif name not in ("floor", "table") and not name.startswith("obstacle_"):
            act.add(i)
            if name.startswith(("lift_fork_geom", "fork_side_", "fork_hook_", "fork_hull_")):
                rf.add(i)
    assert len(act) > 0 and len(pat) > 0, "missing rescuer or patient geoms"
    return {"cube": cube, "pf": pf, "rf": rf, "pat": pat, "act": act}


class RescueController:
    """Two-robot continuous free-body righting controller with pose-invariant navigation."""

    def __init__(self, sim: Any) -> None:
        assert sim._patient_body >= 0 and sim.model.nu == 8, "RescueController requires 8-actuator rescue scene"
        self.sim = sim
        self._ids = _index_rescue_ids(sim)
        self._geom_sets = _build_geom_sets(sim)
        self.side = 1
        self.mode = "cube" if self._ids["carry_weld"] >= 0 else "direct"
        self.stage = "ready"
        self.drop_target = [0.0, 0.0, 0.022]
        self.last_contact: Dict[str, Any] = {"pc": False, "rc": False, "dc": False, "clear": True}

    def _resolve_mode(self, mode: Optional[str]) -> Optional[str]:
        has_cube = self._ids["carry_weld"] >= 0 and self._ids["cube_body"] >= 0
        if mode == "direct":
            return "direct"
        if mode == "cube":
            return "cube" if has_cube else None
        if mode in ("auto", None):
            return "cube" if has_cube else "direct"
        raise ValueError(f"unknown rescue mode: {mode!r}")

    def patient_tilt_deg(self) -> float:
        up_z = _clamp(float(self.sim.data.xmat[self._ids["pat_chassis"]][8]), -1.0, 1.0)
        return math.degrees(math.acos(up_z))

    def sample_contacts(self, has_cube: Optional[bool] = None) -> Dict[str, Any]:
        """Inspect MuJoCo contacts across rescuer, patient, and optional Light Cube."""
        use_cube = (self.mode == "cube") if has_cube is None else has_cube
        data, gs = self.sim.data, self._geom_sets
        pc = rc = dc = False
        clear = True
        for i in range(int(data.ncon)):
            ga, gb = int(data.contact[i].geom1), int(data.contact[i].geom2)
            if ga in gs["cube"] or gb in gs["cube"]:
                other = gb if ga in gs["cube"] else ga
                pc = pc or (other in gs["pf"])
                rc = rc or (other in gs["rf"])
            if (ga in gs["act"] and gb in gs["pat"]) or (gb in gs["act"] and ga in gs["pat"]):
                dc, clear = True, False
                rc = rc or ((not use_cube) and (ga in gs["rf"] or gb in gs["rf"]))
            elif (ga in gs["act"] and gb in gs["cube"]) or (gb in gs["act"] and ga in gs["cube"]):
                clear = False
        self.last_contact = {"pc": pc, "rc": rc, "dc": dc, "clear": clear}
        return self.last_contact

    def is_rescuer_clear(self) -> bool:
        gs, data = self._geom_sets, self.sim.data
        for i in range(int(data.ncon)):
            ga, gb = int(data.contact[i].geom1), int(data.contact[i].geom2)
            if ((ga in gs["act"] and (gb in gs["pat"] or gb in gs["cube"]))
                    or (gb in gs["act"] and (ga in gs["pat"] or ga in gs["cube"]))):
                return False
        return True

    def _pose_robots_raw(self, s_code: int, px_m: float, py_m: float, pz_m: float, p_yaw: float,
                         rx_m: float, ry_m: float, r_yaw: float, lift_0: float) -> None:
        import mujoco
        d, q, ids = self.sim.data, self._ids["q"], self._ids
        lo = float(self.sim.d["lift_angle_min"])
        d.qvel[:] = 0.0
        d.ctrl[:] = 0.0
        d.qpos[q["pat_root"]:q["pat_root"] + 7] = [px_m, py_m, pz_m, *sideways_quat(s_code, p_yaw)]
        d.qpos[q["pat_head"]], d.qpos[q["pat_lift"]], d.qpos[q["pat_wrist"]] = 0.0, lo, -lo
        d.ctrl[ids["pat_lift_act"]] = lo
        d.qpos[q["root"]:q["root"] + 7] = [rx_m, ry_m, 0.001, *_axis_quat(0.0, 0.0, 1.0, r_yaw)]
        d.qpos[q["head"]], d.qpos[q["lift"]], d.qpos[q["wrist"]] = 0.0, lift_0, -lift_0
        d.ctrl[ids["lift_act"]] = lift_0
        mujoco.mj_forward(self.sim.model, d)

    def reset_scene(self, side: Any = "right", mode: Optional[str] = "auto") -> None:
        """Reset two-robot scene at the canonical Web rescue poses."""
        import mujoco
        s_code = _normalize_side(side, allow_upright=True)
        resolved = self._resolve_mode(mode) or "direct"
        lo, hi = float(self.sim.d["lift_angle_min"]), float(self.sim.d["lift_angle_max"])
        self.side = 1 if s_code == 0 else s_code
        self.mode = resolved
        pz = 0.001 if s_code == 0 else 0.039
        lift_0 = hi if resolved == "cube" else lo
        self._pose_robots_raw(s_code, 0.0, 0.0, pz, 0.0, 0.0, 0.0, 0.0, lift_0)
        ids, d, m = self._ids, self.sim.data, self.sim.model
        fork_x, fork_y = float(d.geom_xpos[ids["pat_fork_geom"]][0]), float(d.geom_xpos[ids["pat_fork_geom"]][1])
        half_depth = float(m.geom_size[ids["pat_fork_geom"]][0])
        lane_y = fork_y + self.side * (0.022 + half_depth + 0.0005)
        self.drop_target = [fork_x, lane_y, 0.022]
        d.qpos[ids["q"]["root"]:ids["q"]["root"] + 3] = [fork_x - 0.056 - APPROACH_STANDOFF_M, lane_y, 0.001]
        mujoco.mj_forward(m, d)
        self._place_cube_after_reset(resolved)
        self.stage = "ready"
        self.last_contact = {"pc": False, "rc": False, "dc": False, "clear": True}

    def _place_cube_after_reset(self, resolved: str) -> None:
        import mujoco
        ids, d, m = self._ids, self.sim.data, self.sim.model
        q_cube = ids["q"]["cube_root"]
        if q_cube < 0:
            return
        if resolved == "cube" and ids["carry_weld"] >= 0:
            fp, fm, fq = d.xpos[ids["fork_body"]], d.xmat[ids["fork_body"]].reshape(3, 3), d.xquat[ids["fork_body"]]
            pos = fp + fm @ np.array(CARRY_RELPOSE, dtype=float)
            d.qpos[q_cube:q_cube + 7] = [float(pos[0]), float(pos[1]), float(pos[2]), float(fq[0]), float(fq[1]), float(fq[2]), float(fq[3])]
            mujoco.mj_forward(m, d)
            d.eq_active[ids["carry_weld"]] = 1
        else:
            if ids["carry_weld"] >= 0:
                d.eq_active[ids["carry_weld"]] = 0
            d.qpos[q_cube:q_cube + 7] = [0.25, -self.side * 0.25, 0.0225, 1.0, 0.0, 0.0, 0.0]
        mujoco.mj_forward(m, d)

    def place_poses(self, side: Any = "right", patient_xy_mm: Tuple[float, float] = (0.0, 0.0),
                    frame_yaw_deg: float = 0.0, rescuer_xy_mm: Tuple[float, float] = (-200.0, 0.0),
                    rescuer_yaw_deg: float = 0.0, settle_ticks: int = 120) -> None:
        """Place patient and rescuer at arbitrary world poses, settle contacts, and zero odometry."""
        import mujoco
        s_code = _normalize_side(side, allow_upright=True)
        assert 0 <= settle_ticks <= 600, "settle ticks out of range"
        lo = float(self.sim.d["lift_angle_min"])
        self.side = 1 if s_code == 0 else s_code
        self.mode = "direct"
        pz = 0.001 if s_code == 0 else 0.039
        self._pose_robots_raw(
            s_code, patient_xy_mm[0] * MM, patient_xy_mm[1] * MM, pz, math.radians(frame_yaw_deg),
            rescuer_xy_mm[0] * MM, rescuer_xy_mm[1] * MM, math.radians(rescuer_yaw_deg), lo,
        )
        self._place_cube_after_reset("direct")
        substeps = max(1, int(round(self.sim.v["control_period_ms"] / self.sim.v["sim_timestep_ms"])))
        for _ in range(settle_ticks):
            for _ in range(substeps):
                mujoco.mj_step(self.sim.model, self.sim.data)
        self.sim._yaw_prev = self.sim._yaw_total = self.sim._yaw()
        self.sim._odom_offset_mm = [0.0, 0.0]
        self.sim._odom_yaw_offset = 0.0
        self.sim._publish_state()
        self.stage = "ready"

    def _build_waypoints(self, side: int, ref_x_local_m: float,
                         patient_xy_m: Tuple[float, float], frame_yaw_rad: float) -> List[Tuple[Tuple[float, float], float]]:
        c, s = math.cos(frame_yaw_rad), math.sin(frame_yaw_rad)
        to_w = lambda lx, ly: (patient_xy_m[0] + c * lx - s * ly, patient_xy_m[1] + s * lx + c * ly)
        yaw_loc = 168.7 * DEG * side
        tgt_l = (ref_x_local_m + 0.025, 0.038 * side)
        app_l = (tgt_l[0] - 0.140 * math.cos(yaw_loc), tgt_l[1] - 0.140 * math.sin(yaw_loc))
        rx, ry, _ = self.sim.pose_mm()
        dx0, dy0 = rx * MM - patient_xy_m[0], ry * MM - patient_xy_m[1]
        rx_l, ry_l = c * dx0 + s * dy0, -s * dx0 + c * dy0
        tail = [(to_w(app_l[0] + 0.02, -0.15 * side), _wrap(frame_yaw_rad)),
                (to_w(app_l[0], app_l[1]), _wrap(frame_yaw_rad + yaw_loc))]
        if rx_l >= 0.09:
            return tail
        if ry_l * side <= 0.06:
            return [(to_w(rx_l, -0.15 * side), _wrap(frame_yaw_rad))] + tail
        return [(to_w(rx_l, 0.15 * side), _wrap(frame_yaw_rad)),
                (to_w(app_l[0] + 0.06, 0.15 * side), _wrap(frame_yaw_rad))] + tail

    def start_rescue(self, mode: Optional[str] = "auto",
                     target_pose: Optional[Dict[str, Any]] = None) -> Optional[_RescueCtx]:
        """Initialize rescue state machine from either canonical poses or recognized target_pose."""
        resolved = self._resolve_mode(mode)
        if resolved is None:
            return None
        ids, d, data = self._ids, self.sim.d, self.sim.data
        if target_pose is not None:
            side_int = _normalize_side(target_pose["side"])
            pat_xy_m = (float(target_pose["x_mm"]) * MM, float(target_pose["y_mm"]) * MM)
            fy = math.radians(float(target_pose["frame_yaw_deg"]))
            self.side, self.mode = side_int, resolved
        else:
            weld_off = resolved == "cube" and (ids["carry_weld"] < 0 or data.eq_active[ids["carry_weld"]] == 0)
            if self.patient_tilt_deg() < 15.0 or self.stage != "ready" or weld_off:
                self.reset_scene(self.side, resolved)
            pat_xy_m, fy = (0.0, 0.0), 0.0
        lo, hi = float(d["lift_angle_min"]), float(d["lift_angle_max"])
        start_tilt = self.patient_tilt_deg()
        wps = None if resolved == "cube" else self._build_waypoints(self.side, 0.0113, pat_xy_m, fy)
        ctx = _RescueCtx(
            rescue_mode=resolved, side=self.side, prev_level=self.sim.control_level,
            stage="stage_a" if resolved == "cube" else "stage_c_nav",
            sub_phase="approach" if resolved == "cube" else "to_wp",
            patient_xy_m=pat_xy_m, frame_yaw_rad=fy, waypoints=wps, pat_lift_hold=lo,
            start_tilt_deg=start_tilt, closest_tilt_deg=start_tilt, lift_lo=lo, lift_hi=hi,
            deadline_tick=self.sim.tick + int(round(45.0 / self.sim.dt)),
        )
        self.stage = ctx.stage
        return ctx

    def _step_stage_a(self, ctx: _RescueCtx) -> bool:
        data, ids = self.sim.data, self._ids
        if ctx.stage_ticks >= STAGE_A_MAX_TICKS:
            ctx.stages.append("stage_a")
            ctx.stage, ctx.sub_phase, ctx.stage_ticks, ctx.pat_start_s = "stage_b", "ramp", 0, float(data.time)
            return True
        cx = float(data.xpos[ids["chassis"]][0])
        stop_x, reverse_x = self.drop_target[0] - 0.0555, self.drop_target[0] - 0.0555 - DOCK_STANDOFF_M
        if ctx.sub_phase == "approach" and cx >= stop_x:
            ctx.sub_phase = "lower"
        if ctx.sub_phase == "lower" and float(data.qpos[ids["q"]["lift"]]) <= 0.0:
            if ctx.released_at_s is None:
                data.eq_active[ids["carry_weld"]] = 0
                ctx.released_at_s = float(data.time)
            if float(data.time) - ctx.released_at_s >= 0.15:
                ctx.sub_phase = "reverse"
        if ctx.sub_phase == "reverse" and cx <= reverse_x:
            ctx.stages.append("stage_a")
            ctx.stage, ctx.sub_phase, ctx.stage_ticks, ctx.pat_start_s = "stage_b", "ramp", 0, float(data.time)
            return True
        spd = 40.0 if ctx.sub_phase == "approach" else (0.0 if ctx.sub_phase == "lower" else -40.0)
        drv = _tread_drive(self.sim.v, float(data.qvel[ids["wheel_fl_dof"]]), spd)
        lift = ctx.lift_hi if ctx.sub_phase == "approach" else (0.0 if ctx.sub_phase == "lower" else ctx.lift_lo)
        self.sim._rescue_ctrl = {"left": drv, "right": drv, "lift": lift, "patient_lift": ctx.lift_lo}
        ctx.stage_ticks += 1
        return False

    def _step_stage_b(self, ctx: _RescueCtx) -> bool:
        data = self.sim.data
        ramp = _clamp((float(data.time) - ctx.pat_start_s) / 0.5, 0.0, 1.0)
        pat_lift = ctx.lift_lo + 15.0 * DEG * ramp
        ctx.pat_lift_hold = pat_lift
        if ctx.stage_ticks >= STAGE_B_TICKS:
            cube_pos = data.xpos[self._ids["cube_body"]]
            dx, dy = float(cube_pos[0]) - ctx.patient_xy_m[0], float(cube_pos[1]) - ctx.patient_xy_m[1]
            ref_x = math.cos(ctx.frame_yaw_rad) * dx + math.sin(ctx.frame_yaw_rad) * dy
            ctx.waypoints = self._build_waypoints(ctx.side, ref_x, ctx.patient_xy_m, ctx.frame_yaw_rad)
            ctx.stages.append("stage_b")
            ctx.stage, ctx.sub_phase, ctx.wp_index, ctx.stage_ticks = "stage_c_nav", "to_wp", 0, 0
            return True
        self.sim._rescue_ctrl = {"left": 0.0, "right": 0.0, "lift": ctx.lift_lo, "patient_lift": pat_lift}
        ctx.stage_ticks += 1
        return False

    def _step_stage_c_nav(self, ctx: _RescueCtx) -> bool:
        assert ctx.waypoints is not None, "missing rescue waypoints"
        lift_h0 = ctx.lift_lo + 0.23 * (ctx.lift_hi - ctx.lift_lo)
        if ctx.wp_index >= len(ctx.waypoints):
            ctx.stages.append("stage_c_nav")
            ctx.stage, ctx.stage_ticks = "stage_c_settle", 0
            return True
        if ctx.stage_ticks >= WAYPOINT_MAX_TICKS:
            if ctx.sub_phase == "to_wp":
                ctx.sub_phase, ctx.stage_ticks = "align", 0
            else:
                ctx.wp_index += 1
                ctx.sub_phase, ctx.stage_ticks = "to_wp", 0
            return True
        v_cmd, w_cmd, advanced = self._nav_drive(ctx, ctx.waypoints[ctx.wp_index])
        if advanced:
            return True
        self.sim._rescue_ctrl = {
            "left": _clamp(v_cmd - w_cmd, -1.0, 1.0), "right": _clamp(v_cmd + w_cmd, -1.0, 1.0),
            "lift": lift_h0, "patient_lift": ctx.pat_lift_hold,
        }
        ctx.stage_ticks += 1
        return False

    def _nav_drive(self, ctx: _RescueCtx, goal: Tuple[Tuple[float, float], float]) -> Tuple[float, float, bool]:
        x_mm, y_mm, _ = self.sim.pose_mm()
        cyaw = self.sim._yaw()
        if ctx.sub_phase == "to_wp":
            dx, dy = goal[0][0] - x_mm * MM, goal[0][1] - y_mm * MM
            dist = math.hypot(dx, dy)
            if dist <= 0.003:
                ctx.sub_phase, ctx.stage_ticks = "align", 0
                return 0.0, 0.0, True
            err = _wrap(math.atan2(dy, dx) - cyaw)
            turn_only = abs(err) > 10.0 * DEG
            vc = 0.0 if turn_only else _clamp(3.5 * dist + 0.22, 0.22, 0.55)
            sign = 1.0 if err >= 0.0 else -1.0
            wc = _clamp(2.2 * err + 0.18 * sign, -0.65, 0.65) if turn_only else _clamp(1.8 * err, -0.35, 0.35)
            return vc, wc, False
        err = _wrap(goal[1] - cyaw)
        if abs(err) <= 1.5 * DEG:
            ctx.wp_index += 1
            ctx.sub_phase, ctx.stage_ticks = "to_wp", 0
            return 0.0, 0.0, True
        sign = 1.0 if err >= 0.0 else -1.0
        return 0.0, _clamp(2.0 * err + 0.18 * sign, -0.6, 0.6), False

    def _step_stage_c_lever(self, ctx: _RescueCtx) -> Optional[Dict[str, Any]]:
        t_now = float(self.sim.data.time)
        tilt = self.patient_tilt_deg()
        ctx.closest_tilt_deg = min(ctx.closest_tilt_deg, tilt)
        if ctx.stage_ticks > 0:
            if ctx.lever_hit_s is None and (self.last_contact["rc"] or self.last_contact["dc"]):
                ctx.lever_hit_s = t_now - ctx.lever_start_s
            ctx.direct_ticks += int(self.last_contact["dc"])
            ctx.fork_cube_ticks += int(self.last_contact["rc"])
        if ctx.stage_ticks >= LEVER_TICKS:
            ctx.stages.append("stage_c_lever")
            ctx.stage = self.stage = "done"
            self.sim._rescue_ctrl = None
            return {
                "done": True, "result": "completed", "mode": ctx.rescue_mode,
                "side": "right" if ctx.side == 1 else "left", "stages": list(ctx.stages),
                "start_tilt_deg": round(ctx.start_tilt_deg, 3), "final_tilt_deg": round(tilt, 3),
                "closest_tilt_deg": round(ctx.closest_tilt_deg, 3), "rescuer_clear": self.is_rescuer_clear(),
                "direct_contact_ticks": ctx.direct_ticks, "fork_cube_ticks": ctx.fork_cube_ticks,
            }
        t = t_now - ctx.lever_start_s
        elapsed = (t - ctx.lever_hit_s) if ctx.lever_hit_s is not None else (max(-1.0, t - 1.1) if t > 1.1 else -1.0)
        rise = _clamp((elapsed - 0.09) / 0.23, 0.0, 1.0)
        lower = _clamp((elapsed - 1.84) / 0.45, 0.0, 1.0)
        lift = ctx.lift_lo + (ctx.lift_hi - ctx.lift_lo) * (0.23 + 0.77 * rise) * (1.0 - lower)
        drv = 0.92 if elapsed < 0.84 else (-0.50 if elapsed < 1.64 else 0.0)
        self.sim._rescue_ctrl = {"left": drv, "right": drv, "lift": lift, "patient_lift": ctx.pat_lift_hold}
        ctx.stage_ticks += 1
        return None

    def step(self, ctx: _RescueCtx) -> Dict[str, Any]:
        """Advance rescue state machine by one 5 ms control tick."""
        for _ in range(MAX_STAGE_TRANSITIONS):
            self.stage = ctx.stage
            if ctx.stage == "stage_a" and not self._step_stage_a(ctx):
                return {"running": True}
            elif ctx.stage == "stage_b" and not self._step_stage_b(ctx):
                return {"running": True}
            elif ctx.stage == "stage_c_nav" and not self._step_stage_c_nav(ctx):
                return {"running": True}
            elif ctx.stage == "stage_c_settle":
                if ctx.stage_ticks >= SETTLE_TICKS:
                    ctx.stages.append("stage_c_settle")
                    ctx.stage, ctx.stage_ticks, ctx.lever_start_s = "stage_c_lever", 0, float(self.sim.data.time)
                else:
                    lift_h0 = ctx.lift_lo + 0.23 * (ctx.lift_hi - ctx.lift_lo)
                    self.sim._rescue_ctrl = {"left": 0.0, "right": 0.0, "lift": lift_h0, "patient_lift": ctx.pat_lift_hold}
                    ctx.stage_ticks += 1
                    return {"running": True}
            elif ctx.stage == "stage_c_lever":
                out = self._step_stage_c_lever(ctx)
                return out if out is not None else {"running": True}
        raise RuntimeError(f"rescue state machine exceeded {MAX_STAGE_TRANSITIONS} transitions in one tick")

    def run_rescue(self, mode: Optional[str] = "auto", target_pose: Optional[Dict[str, Any]] = None,
                   max_ticks: int = 9000) -> Dict[str, Any]:
        """Run the full continuous rescue maneuver and return metrics including rescuer clearance."""
        assert 1 <= max_ticks <= 20000, "max_ticks out of bounds"
        ctx = self.start_rescue(mode=mode, target_pose=target_pose)
        assert ctx is not None, f"rescue mode {mode!r} unavailable"
        peak_lift_mm = 0.0
        self.sim.control_level = robot.CONTROL_OVERRIDE
        try:
            for _ in range(max_ticks):
                step_out = self.step(ctx)
                self.sim.step(1)
                self.sample_contacts(ctx.rescue_mode == "cube")
                if ctx.stage == "stage_c_lever":
                    peak_lift_mm = max(peak_lift_mm, self.sim.lift_height_mm())
                if not step_out.get("running", False):
                    step_out["peak_lever_lift_mm"] = round(peak_lift_mm, 3)
                    return step_out
        finally:
            self.sim._rescue_ctrl = None
            self.sim.control_level = ctx.prev_level
        return {
            "done": True, "result": robot.RESULT_TIMEOUT, "mode": ctx.rescue_mode,
            "side": "right" if ctx.side == 1 else "left", "stages": list(ctx.stages),
            "start_tilt_deg": round(ctx.start_tilt_deg, 3), "final_tilt_deg": round(self.patient_tilt_deg(), 3),
            "closest_tilt_deg": round(ctx.closest_tilt_deg, 3), "peak_lever_lift_mm": round(peak_lift_mm, 3),
            "rescuer_clear": self.is_rescuer_clear(), "direct_contact_ticks": ctx.direct_ticks,
            "fork_cube_ticks": ctx.fork_cube_ticks,
        }


def make_rescue_sim(model: str = "vector_1", with_cube: bool = True, exclude_robot_contacts: bool = False,
                    obstacles: Sequence[Sequence[float]] = (), noise_seed: int = 1) -> Any:
    """Instantiate a two-robot (rescuer + patient_) MuJoCo 4.0.1 VectorSim scene."""
    import mujoco
    assert model in params.MODELS, f"unknown model {model!r}"
    v = params.values(params.load(model=model))
    xml = mjcf.build_rescue_mjcf(v, with_cube=with_cube, exclude_robot_contacts=exclude_robot_contacts, obstacles=obstacles)
    sim = robot.VectorSim(values=v, noise_seed=noise_seed)
    sim.model = mujoco.MjModel.from_xml_string(xml)
    sim.data = mujoco.MjData(sim.model)
    sim._index_model()
    sim._init_commands()
    ctrl = RescueController(sim)
    ctrl.reset_scene(side="right", mode="auto")
    sim._publish_state()
    sim.rescue = ctrl
    return sim


def handoff_rescue(ctrl: RescueController, spec: Optional[Dict[str, Any]] = None,
                   scan_if_needed: bool = True) -> Dict[str, Any]:
    """Run vision-to-righting handoff with stage-separated outcome attribution."""
    assert ctrl is not None and ctrl.sim is not None, "valid RescueController required"
    obs = recognize_distress(ctrl.sim, spec=spec)
    scan_steps = 0
    if not obs["detected"] and scan_if_needed:
        for step_idx in range(1, MAX_SCAN_TURNS + 1):
            ctrl.sim.turn_in_place(45.0)
            ctrl.sim.advance(0.1)
            scan_steps = step_idx
            obs = recognize_distress(ctrl.sim, spec=spec)
            if obs["detected"]:
                break
    if not obs["detected"]:
        return {"outcome": "not_detected", "succeeded": False, "attempted_rescue": False,
                "stage_failure": "recognition_missed", "scan_steps": scan_steps, "detection": obs, "rescue": None}
    if not obs["needs_rescue"] or obs["side"] not in ("right", "left"):
        return {"outcome": "upright_ignored", "succeeded": False, "attempted_rescue": False,
                "stage_failure": None, "scan_steps": scan_steps, "detection": obs, "rescue": None}
    res = ctrl.run_rescue(mode="direct", target_pose=obs)
    ok = res["result"] == "completed" and res["final_tilt_deg"] < 10.0 and bool(res["rescuer_clear"])
    failure = None if ok else ("alignment_miss" if res["direct_contact_ticks"] == 0 else "righting_failed")
    return {
        "outcome": "succeeded" if ok else "failed", "succeeded": ok, "attempted_rescue": True,
        "stage_failure": failure, "scan_steps": scan_steps, "detection": obs, "rescue": res,
    }
