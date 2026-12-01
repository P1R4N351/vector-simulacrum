"""Analyze Vector 2.0 mechanistic captures (Visits 4/5/6) against canonical MuJoCo 4.0.1."""

from __future__ import annotations

import csv
import json
import math
import statistics
import sys
from pathlib import Path
from typing import Any, Dict, List, Sequence, Tuple

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from simulacrum import autonomy, mjcf, params, prox, robot

MAX_SIM_TICKS = 6000
ON_CHARGER_BIT = 4096
CLIFF_BIT = 16384


def load_sdk_rows(path: Path) -> List[Dict[str, str]]:
    """Load non-empty SDK CSV rows."""
    assert path.is_file(), f"missing SDK CSV: {path}"
    with path.open("r", encoding="utf-8", newline="") as handle:
        rows = list(csv.DictReader(handle))
    assert len(rows) > 100, f"too few SDK rows in {path}"
    return rows


def load_zed_rows(path: Path, min_score: float = 0.0) -> List[Dict[str, Any]]:
    """Load valid ZED stereo pose frames with optional score floor."""
    assert path.is_file(), f"missing ZED jsonl: {path}"
    assert 0.0 <= min_score <= 1.0, "invalid ZED score floor"
    rows = [json.loads(line) for line in path.open("r", encoding="utf-8") if line.strip()]
    found = [r for r in rows if r.get("found") and float(r.get("score", 0.0)) >= min_score]
    assert len(found) > 100, f"too few ZED frames in {path}"
    return found


def write_csv(path: Path, rows: Sequence[Dict[str, Any]]) -> None:
    """Write uniform list of dicts to CSV."""
    assert len(rows) > 0 and path.parent.exists(), f"invalid write target {path}"
    with path.open("w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0].keys()), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def make_v2_dock_sim(start_docked: bool, head_deg: float, lift_mm: float,
                     noise_seed: int = 42) -> robot.VectorSim:
    """Instantiate canonical Vector 2.0 VectorSim on free-cube + dock table scene."""
    assert 32.0 <= lift_mm <= 92.0, f"invalid lift height {lift_mm}"
    v2 = params.values(params.load(model="vector_2"))
    xml = mjcf.build_mjcf(v2, (), cube="free", dock="scene")
    sim = robot.VectorSim(values=v2, noise_seed=noise_seed, control_level=robot.CONTROL_OVERRIDE)
    sim.model = mujoco.MjModel.from_xml_string(xml)
    sim.data = mujoco.MjData(sim.model)
    sim._index_model()
    sim._init_commands()
    autonomy._place_docked(sim, head_deg, lift_mm) if start_docked else sim._place((0.0, 0.0), 0.0)
    if not start_docked:
        sim._pose_servos(head_deg, lift_mm)
    sim.body_range_clock = True
    sim._settle()
    sim.has_control, sim._cancelled = True, False
    autonomy.sync_dock_contact(sim)
    sim._publish_state()
    return sim


def analyze_lift_deadband(rows: Sequence[Dict[str, str]]) -> List[Dict[str, Any]]:
    """Quantify upward/downward firmware lift deadband vs continuous Vector 2.0 sim."""
    states = [r for r in rows if r["event"] == "state"]
    bases = [r for r in rows if r["event"] == "deadband_base"]
    cmds = [r for r in rows if r["event"] == "deadband_cmd"]
    assert len(bases) == 16 and len(cmds) == 16, "expected 16 deadband trials"
    v2 = params.values(params.load(model="vector_2"))
    out: List[Dict[str, Any]] = []
    for base_ev, cmd_ev in zip(bases, cmds):
        kv = dict(p.split("=") for p in cmd_ev["detail"].split() if "=" in p)
        wb = [float(r["lift_mm"]) for r in states if float(base_ev["s"]) + 0.25 <= float(r["s"]) <= float(base_ev["s"]) + 0.48]
        wc = [float(r["lift_mm"]) for r in states if float(cmd_ev["s"]) + 0.30 <= float(r["s"]) <= float(cmd_ev["s"]) + 0.58]
        assert len(wb) >= 2 and len(wc) >= 2, f"sparse deadband window {cmd_ev['detail']}"
        b_mm, e_mm, tgt_mm = statistics.mean(wb), statistics.mean(wc), float(kv["tgt"])
        sim = robot.VectorSim(values=v2, head_deg=0.0, lift_mm=b_mm, noise_seed=0)
        assert sim.command_lift_height(tgt_mm), "sim rejected deadband lift target"
        sim.advance(0.60)
        sim_mv = sim.states[-1].lift_height_mm - b_mm
        out.append({
            "dir": kv["dir"], "cmd_delta_mm": kv["delta"], "base_actual_mm": f"{b_mm:.2f}",
            "target_mm": f"{tgt_mm:.1f}", "eff_delta_mm": f"{tgt_mm - b_mm:+.2f}",
            "actual_move_mm": f"{e_mm - b_mm:+.2f}", "moved": int(abs(e_mm - b_mm) >= 1.0),
            "sim_move_mm": f"{sim_mv:+.2f}",
        })
    return out


def _sim_rebound_lower(loc: str, start_mm: float, dur_s: float, seed: int) -> Tuple[float, float, float, float]:
    """Replay one 64->52 mm lower on docked or flat canonical Vector 2.0."""
    assert loc in ("dock", "flat") and 32.0 <= start_mm <= 92.0, "bad rebound sim args"
    sim = make_v2_dock_sim(start_docked=(loc == "dock"), head_deg=0.0, lift_mm=start_mm, noise_seed=seed)
    assert sim.command_lift_height(start_mm), "pre-hold failed"
    sim.advance(0.50)
    t_cmd = sim.tick * sim.dt
    sim.states.clear()
    assert sim.command_lift_height(52.0, duration_s=dur_s), "lower rejected"
    sim.advance(1.20)
    vals = [s.lift_height_mm for s in sim.states]
    h0, hmin, hend = vals[0], min(vals), vals[-1]
    t90 = next((s.time_s - t_cmd for s in sim.states if s.lift_height_mm <= h0 - 0.9 * (h0 - hend)), float("nan"))
    return hmin, hend, hend - hmin, t90 * 1000.0


def analyze_rebound_matrix(rows: Sequence[Dict[str, str]]) -> List[Dict[str, Any]]:
    """Score 64->52 mm lowers across dur=(0,0.3,0.6,1.0) on dock and 0.60 s off-dock."""
    states = [r for r in rows if r["event"] == "state"]
    cmds = [r for r in rows if r["event"] == "cmd_rebound"]
    assert len(cmds) == 15, f"expected 15 rebound lowers, got {len(cmds)}"
    out: List[Dict[str, Any]] = []
    for idx, cmd in enumerate(cmds):
        kv = dict(p.split("=") for p in cmd["detail"].split() if "=" in p)
        tc, loc, dur = float(cmd["s"]), kv["loc"], float(kv["dur"])
        post = [r for r in states if tc <= float(r["s"]) <= tc + 1.20]
        settle = [float(r["lift_mm"]) for r in states if tc + 0.80 <= float(r["s"]) <= tc + 1.20]
        assert len(post) >= 8 and len(settle) >= 3, f"sparse rebound {cmd['detail']}"
        h0, hmin, hend = float(post[0]["lift_mm"]), min(float(r["lift_mm"]) for r in post), statistics.mean(settle)
        t90 = next((float(r["s"]) - tc for r in post if float(r["lift_mm"]) <= h0 - 0.9 * (h0 - hend)), float("nan"))
        smin, send, sreb, st90 = _sim_rebound_lower(loc, h0, dur, idx)
        out.append({
            "loc": loc, "dur_s": f"{dur:.2f}", "cyc": kv["cyc"], "start_mm": f"{h0:.2f}",
            "phys_min_mm": f"{hmin:.2f}", "phys_end_mm": f"{hend:.2f}", "phys_rebound_mm": f"{hend - hmin:.2f}",
            "phys_t90_ms": f"{t90 * 1000.0:.0f}", "sim_min_mm": f"{smin:.2f}",
            "sim_end_mm": f"{send:.2f}", "sim_rebound_mm": f"{sreb:.2f}", "sim_t90_ms": f"{st90:.0f}",
        })
    return out


def analyze_tof_stock_shoulder(rows: Sequence[Dict[str, str]]) -> List[Dict[str, Any]]:
    """Score 17 reset-assisted lift steps vs v2 (printed fork) and v1 (stock fork) ProxSensor."""
    states = [r for r in rows if r["event"] == "state"]
    pre = [float(r["prox_mm"]) for r in states if r["phase"] == "position_flat" and int(r["found_obj"])]
    cmds = [r for r in rows if r["event"] == "cmd_tof_reset"]
    assert len(pre) >= 3 and len(cmds) == 17, "missing baseline or ToF reset commands"
    wall_mm = float(statistics.median(pre[-5:]))
    z_noise = {"tof_range_std_fraction": 0.0, "tof_weak_distance_sd_mm": 0.0}
    v2 = params.values(params.load(model="vector_2"), z_noise)
    v1 = params.values(params.load(model="vector_1"), z_noise)
    n_rays = len(prox.ray_directions(v2))
    out: List[Dict[str, Any]] = []
    for cmd in cmds:
        tc = float(cmd["s"])
        win = [r for r in states if tc + 0.30 <= float(r["s"]) <= tc + 0.58]
        assert len(win) >= 2, f"sparse ToF window {cmd['detail']}"
        lh = statistics.mean(float(r["lift_mm"]) for r in win)
        r2 = prox.ProxSensor(v2, noise_seed=0).read([wall_mm] * n_rays, lh, 0.0)
        r1 = prox.ProxSensor(v1, noise_seed=0).read([wall_mm] * n_rays, lh, 0.0)
        out.append({
            "cmd_mm": cmd["detail"].split("=")[1], "wall_mm": f"{wall_mm:.1f}", "phys_lift_mm": f"{lh:.2f}",
            "phys_prox_mm": f"{statistics.mean(float(r['prox_mm']) for r in win):.2f}",
            "v2_sim_prox_mm": f"{r2.distance_mm:.2f}", "v1_sim_prox_mm": f"{r1.distance_mm:.2f}",
            "phys_q": f"{statistics.mean(float(r['prox_q']) for r in win):.3f}",
            "v2_sim_q": f"{r2.signal_quality:.3f}", "v1_sim_q": f"{r1.signal_quality:.3f}",
            "phys_fov": f"{statistics.mean(float(r['lift_in_fov']) for r in win):.2f}", "v2_sim_fov": int(r2.is_lift_in_fov),
        })
    return out


def _sim_straight_v2(v2: Dict[str, Any], spd: float, dur: float, acc: float,
                     volts: float, is_closed_loop: bool = False) -> Tuple[float, float, float]:
    """Run one Vector 2.0 straight pulse or closed-loop drive at given voltage."""
    assert dur > 0.0 and 3.3 <= volts <= 4.3, "bad straight v2 args"
    sim = robot.VectorSim(values=v2, control_level=robot.CONTROL_OVERRIDE, noise_seed=42)
    sim.battery_volts = volts
    sim.has_control, sim._cancelled = True, False
    if is_closed_loop:
        sim.drive_straight(50.0 if spd > 0.0 else -50.0, abs(spd))
        s_nz = [0.5 * (s.left_wheel_speed_mmps + s.right_wheel_speed_mmps) for s in sim.states if abs(s.left_wheel_speed_mmps) > 5.0]
        s_pk = max((abs(0.5 * (s.left_wheel_speed_mmps + s.right_wheel_speed_mmps)) for s in sim.states), default=0.0)
        return (float(np.mean(s_nz)) if s_nz else 0.0), s_pk, abs(sim.pose_mm()[0])
    sim.set_wheel_motors(spd, spd, acc, acc)
    sim.advance(dur)
    sim.set_wheel_motors(0.0, 0.0, 0.0, 0.0)
    sim.advance(0.60)
    s_mid = [0.5 * (s.left_wheel_speed_mmps + s.right_wheel_speed_mmps) for s in sim.states if 0.5 * dur <= s.time_s <= dur]
    s_pk = max(abs(0.5 * (s.left_wheel_speed_mmps + s.right_wheel_speed_mmps)) for s in sim.states)
    return (float(np.mean(s_mid)) if s_mid else 0.0), s_pk, abs(sim.pose_mm()[0])


def analyze_slip_and_ceiling(rows: Sequence[Dict[str, str]]) -> List[Dict[str, Any]]:
    """Score centerline slip ablation and open-table 240-320 mm/s straight ceiling."""
    states = [r for r in rows if r["event"] == "state"]
    cmds = [r for r in rows if r["event"] in ("slip_cmd", "wheel_cmd") and not r["phase"].startswith("spin_")]
    stops = [r for r in rows if r["event"] in ("slip_stop", "wheel_stop") and not r["phase"].startswith("spin_")]
    assert len(cmds) == 14 and len(stops) == 14, f"expected 14 straight moves, got {len(cmds)}"
    v2 = params.values(params.load(model="vector_2"))
    return [_score_straight_row(states, v2, c, s) for c, s in zip(cmds, stops)]


def _score_straight_row(states: Sequence[Dict[str, str]], v2: Dict[str, Any],
                        cmd: Dict[str, str], stop: Dict[str, str]) -> Dict[str, Any]:
    """Compute physical odometry, ToF d_prox, and canonical Vector 2.0 prediction."""
    tc, ts = float(cmd["s"]), float(stop["s"])
    dur = ts - tc
    kv = dict(p.split("=") for p in cmd["detail"].split() if "=" in p)
    spd, acc = float(kv["speed"]), float(kv.get("accel", 0.0))
    pre = [r for r in states if tc - 0.30 <= float(r["s"]) <= tc]
    post = [r for r in states if ts + 0.25 <= float(r["s"]) <= ts + 0.75]
    mid = [0.5 * (float(r["wl"]) + float(r["wr"])) for r in states if tc + 0.5 * dur <= float(r["s"]) <= ts]
    assert len(pre) >= 2 and len(post) >= 2, f"sparse move {cmd['phase']}"
    odo = math.hypot(statistics.median(float(r["x_mm"]) for r in post) - statistics.median(float(r["x_mm"]) for r in pre),
                     statistics.median(float(r["y_mm"]) for r in post) - statistics.median(float(r["y_mm"]) for r in pre))
    pk = max(abs(0.5 * (float(r["wl"]) + float(r["wr"]))) for r in states if tc <= float(r["s"]) <= ts + 0.15)
    is_ctr = not cmd["phase"].startswith("open_")
    p0 = [float(r["prox_mm"]) for r in pre if int(r["found_obj"])]
    p1 = [float(r["prox_mm"]) for r in post if int(r["found_obj"])]
    dp = (statistics.median(p0) - statistics.median(p1)) if (is_ctr and p0 and p1) else float("nan")
    sw_m, sw_pk, sdist = _sim_straight_v2(v2, spd, dur, acc, 3.8227, is_closed_loop=(cmd["event"] == "slip_cmd"))
    ratio = (abs(dp) / odo) if (not math.isnan(dp) and odo > 1.0) else float("nan")
    return {
        "phase": cmd["phase"], "cmd_mmps": f"{spd:+.0f}", "accel_mmps2": f"{acc:.0f}", "dur_s": f"{dur:.3f}",
        "phys_w_mid": f"{statistics.mean(mid) if mid else 0.0:+.1f}", "sim_w_mid": f"{sw_m:+.1f}",
        "phys_w_peak": f"{pk:.1f}", "sim_w_peak": f"{sw_pk:.1f}",
        "phys_odo_mm": f"{odo:.1f}", "sim_dist_mm": f"{sdist:.1f}",
        "phys_dprox_mm": f"{dp:+.1f}", "dprox_over_odo": f"{ratio:.3f}",
    }


def analyze_spins(rows: Sequence[Dict[str, str]]) -> List[Dict[str, Any]]:
    """Score 8 alternating 100-320 mm/s spins against canonical Vector 2.0 at 3.8227 V."""
    states = [r for r in rows if r["event"] == "state"]
    cmds = [r for r in rows if r["event"] == "wheel_cmd" and r["phase"].startswith("spin_")]
    stops = [r for r in rows if r["event"] == "wheel_stop" and r["phase"].startswith("spin_")]
    assert len(cmds) == 8 and len(stops) == 8, "expected 8 alternating spins"
    v2 = params.values(params.load(model="vector_2"))
    hoff = math.radians(v2["imu_pitch_offset_deg"])
    out: List[Dict[str, Any]] = []
    for cmd, stop in zip(cmds, stops):
        tc, ts = float(cmd["s"]), float(stop["s"])
        spd = float(cmd["detail"].split("=")[1].split()[0])
        mid = [r for r in states if tc + 0.5 * (ts - tc) <= float(r["s"]) <= ts]
        assert len(mid) >= 3, f"sparse spin {cmd['phase']}"
        wd_p = statistics.mean(float(r["wr"]) - float(r["wl"]) for r in mid)
        yaw_p = statistics.mean(float(r["gz"]) * math.cos(math.radians(float(r["head_deg"])) + hoff)
                                - float(r["gx"]) * math.sin(math.radians(float(r["head_deg"])) + hoff) for r in mid)
        wd_s, yaw_s = _sim_spin_v2(v2, spd, ts - tc, hoff, 3.8227)
        out.append({
            "phase": cmd["phase"], "cmd_mmps": f"{spd:+.0f}", "dur_s": f"{ts - tc:.3f}",
            "phys_wdiff_mmps": f"{wd_p:+.1f}", "sim_wdiff_mmps": f"{wd_s:+.1f}",
            "phys_yaw_radps": f"{yaw_p:+.3f}", "sim_yaw_radps": f"{yaw_s:+.3f}",
            "phys_gain_rad_per_m": f"{abs(yaw_p) / abs(wd_p) * 1000.0:.2f}",
            "sim_gain_rad_per_m": f"{abs(yaw_s) / abs(wd_s) * 1000.0:.2f}",
        })
    return out


def _sim_spin_v2(v2: Dict[str, Any], spd: float, dur: float, hoff: float, volts: float) -> Tuple[float, float]:
    """Run one alternating spin on canonical Vector 2.0 at given battery voltage."""
    assert abs(spd) > 0.0 and dur > 0.0, "bad spin sim args"
    sim = robot.VectorSim(values=v2, control_level=robot.CONTROL_OVERRIDE, noise_seed=42)
    sim.battery_volts = volts
    sim.has_control, sim._cancelled = True, False
    sim.set_wheel_motors(-spd, spd, 0.0, 0.0)
    sim.advance(dur)
    s_mid = [s for s in sim.states if 0.5 * dur <= s.time_s <= dur]
    wd = float(np.mean([s.right_wheel_speed_mmps - s.left_wheel_speed_mmps for s in s_mid]))
    gz = float(np.mean([s.gyro_radps[2] * math.cos(s.head_angle_rad + hoff)
                        - s.gyro_radps[0] * math.sin(s.head_angle_rad + hoff) for s in s_mid]))
    return wd, gz


def analyze_ramp_ablation(rows: Sequence[Dict[str, str]],
                        zed: Sequence[Dict[str, Any]]) -> List[Dict[str, Any]]:
    """Score Visit 6 recorded -35 mm/s climbs at lift=32 and 48 mm vs Vector 2.0 sim."""
    states = [r for r in rows if r["event"] == "state"]
    cmds = [r for r in rows if r["event"] == "wheel_cmd" and r["phase"].startswith("climb_")]
    stops = [r for r in rows if r["event"] == "wheel_stop" and r["phase"].startswith("climb_")]
    assert len(cmds) == 2 and len(stops) == 2, f"expected 2 Visit 6 climbs, got {len(cmds)}"
    out: List[Dict[str, Any]] = []
    for cmd, stop in zip(cmds, stops):
        out.append(_score_v6_climb(states, zed, cmd, stop))
    return out


def _score_v6_climb(states: Sequence[Dict[str, str]], zed: Sequence[Dict[str, Any]],
                    cmd: Dict[str, str], stop: Dict[str, str]) -> Dict[str, Any]:
    """Score one Visit 6 climb attempt cleanly against ZED and Vector 2.0 dock sim."""
    tc, ts = float(cmd["s"]), float(stop["s"])
    tc_w, ts_w = float(cmd["wall_s"]), float(stop["wall_s"])
    kv = dict(p.split("=") for p in cmd["detail"].split() if "=" in p)
    spd, lift_mm, max_dur = abs(float(kv["speed"])), float(kv["lift"]), float(kv["dur"])
    sub = [r for r in states if tc - 0.1 <= float(r["s"]) <= ts + 0.5]
    assert len(sub) >= 10, f"sparse states for {cmd['phase']}"
    ws = [0.5 * (float(r["wl"]) + float(r["wr"])) for r in sub]
    t_s = [float(r["s"]) for r in sub]
    odo = sum(0.5 * (ws[k] + ws[k + 1]) * (t_s[k + 1] - t_s[k]) for k in range(len(ws) - 1))
    zp0 = [z for z in zed if tc_w - 0.5 <= z["wall"] <= tc_w + 0.1]
    zp1 = [z for z in zed if ts_w + 0.2 <= z["wall"] <= ts_w + 0.8]
    zdx = (statistics.median([z["dock_x_m"] * 1000.0 for z in zp1])
           - statistics.median([z["dock_x_m"] * 1000.0 for z in zp0])) if (zp0 and zp1) else float("nan")
    cliff = any(int(r["status"]) & CLIFF_BIT for r in sub)
    reason = "cliff_detected" if cliff else dict(p.split("=") for p in stop["detail"].split() if "=" in p)["reason"]
    sim_r = _sim_v2_climb_lift(spd, lift_mm, max_dur)
    return {
        "phase": cmd["phase"], "cmd_mmps": f"-{spd:.0f}", "lift_mm": f"{lift_mm:.0f}",
        "dur_s": f"{ts - tc:.2f}", "stop_reason": reason,
        "phys_mounted": int(bool(int(sub[-1]["status"]) & ON_CHARGER_BIT)),
        "phys_odo_mm": f"{odo:+.1f}", "zed_dx_mm": f"{zdx:+.1f}",
        "phys_pitch_min_deg": f"{min(math.degrees(float(r['pitch_rad'])) for r in sub):.2f}",
        "phys_pitch_end_deg": f"{math.degrees(float(sub[-1]['pitch_rad'])):.2f}",
        "sim_mounted": sim_r["sim_mounted"], "sim_dx_mm": f"{sim_r['sim_dx_mm']:+.1f}",
        "sim_pitch_end_deg": f"{sim_r['sim_pitch']:.2f}",
    }


def _sim_v2_climb_lift(spd: float, lift_mm: float, max_dur: float) -> Dict[str, Any]:
    """Run one square climb on canonical Vector 2.0 dock scene at given lift height."""
    assert spd > 0.0 and 32.0 <= lift_mm <= 92.0, "bad sim climb lift args"
    sim = make_v2_dock_sim(start_docked=True, head_deg=0.0, lift_mm=lift_mm, noise_seed=42)
    assert sim.command_lift_height(lift_mm), "lift target failed"
    sim.drive_straight(95.0, 40.0)
    sim.advance(0.40)
    autonomy.sync_dock_contact(sim)
    x0 = sim.pose_mm()[0]
    sim.set_wheel_motors(-spd, -spd)
    for _ in range(min(MAX_SIM_TICKS, int(round(max_dur / sim.dt)))):
        sim.step(1)
        autonomy.sync_dock_contact(sim)
        if sim.charger_contact:
            break
    sim.set_wheel_motors(0.0, 0.0)
    sim.advance(0.60)
    autonomy.sync_dock_contact(sim)
    return {"sim_mounted": int(sim.charger_contact), "sim_dx_mm": sim.pose_mm()[0] - x0, "sim_pitch": math.degrees(sim._pitch())}


def main() -> int:
    """Reproduce all 2026-11-30 Vector 2.0 mechanistic evidence CSV tables."""
    assert HERE.is_dir(), "evidence directory missing"
    r4 = load_sdk_rows(HERE / "visit4-deadband-tof-sdk.csv")
    r5 = load_sdk_rows(HERE / "visit5-slip-ceiling-sdk.csv")
    r6 = load_sdk_rows(HERE / "visit6-ramp-lift-ablation-sdk.csv")
    z6 = load_zed_rows(HERE / "visit6-ramp-lift-ablation-zed.jsonl", min_score=0.55)
    t_db, t_rb, t_tf = analyze_lift_deadband(r4), analyze_rebound_matrix(r4), analyze_tof_stock_shoulder(r4)
    t_sl, t_sp, t_rm = analyze_slip_and_ceiling(r5), analyze_spins(r5), analyze_ramp_ablation(r6, z6)
    write_csv(HERE / "lift-deadband.csv", t_db)
    write_csv(HERE / "lift-rebound-matrix.csv", t_rb)
    write_csv(HERE / "tof-stock-v2-shoulder.csv", t_tf)
    write_csv(HERE / "slip-and-ceiling.csv", t_sl)
    write_csv(HERE / "v2-spin-envelope.csv", t_sp)
    write_csv(HERE / "ramp-lift-ablation.csv", t_rm)
    print(f"deadband={len(t_db)} rebound={len(t_rb)} tof={len(t_tf)} straight={len(t_sl)} spin={len(t_sp)} ramp={len(t_rm)}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
