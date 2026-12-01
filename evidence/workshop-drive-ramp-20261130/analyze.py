"""Analyze Vector 2.0 workshop lift, ToF, straight-drive, and square ramp captures vs. MuJoCo 4.0.1."""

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
    assert 0.0 <= min_score <= 1.0, "invalid ZED score threshold"
    rows = [json.loads(line) for line in path.open("r", encoding="utf-8") if line.strip()]
    found = [r for r in rows if r.get("found") and float(r.get("score", 0.0)) >= min_score]
    assert len(found) > 100, f"too few ZED frames in {path}"
    return found


def write_csv(path: Path, rows: Sequence[Dict[str, Any]]) -> None:
    """Write uniform list of dicts to CSV."""
    assert len(rows) > 0, f"no rows for {path}"
    with path.open("w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0].keys()), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def make_v2_dock_sim(start_docked: bool, head_deg: float, lift_mm: float,
                     noise_seed: int = 42) -> robot.VectorSim:
    """Instantiate canonical Vector 2.0 VectorSim on the free-cube + dock table scene."""
    v2 = params.values(params.load(model="vector_2"))
    xml = mjcf.build_mjcf(v2, (), cube="free", dock="scene")
    sim = robot.VectorSim(values=v2, noise_seed=noise_seed, control_level=robot.CONTROL_OVERRIDE)
    sim.model = mujoco.MjModel.from_xml_string(xml)
    sim.data = mujoco.MjData(sim.model)
    sim._index_model()
    sim._init_commands()
    if start_docked:
        autonomy._place_docked(sim, head_deg, lift_mm)
    else:
        sim._place((0.0, 0.0), 0.0)
        sim._pose_servos(head_deg, lift_mm)
    sim.body_range_clock = True
    sim._settle()
    sim.has_control = True
    sim._cancelled = False
    autonomy.sync_dock_contact(sim)
    sim._publish_state()
    return sim


def _sim_lift_lower(start_mm: float, seed: int) -> Tuple[float, float, float, float]:
    """Run one canonical Vector 2.0 64->52 mm lift lower on the dock."""
    assert 32.0 <= start_mm <= 92.0, f"invalid start lift: {start_mm}"
    sim = make_v2_dock_sim(start_docked=True, head_deg=0.0, lift_mm=start_mm, noise_seed=seed)
    assert sim.command_lift_height(start_mm), "pre-hold lift failed"
    sim.advance(0.5)
    t_cmd = sim.tick * sim.dt
    sim.states.clear()
    assert sim.command_lift_height(52.0, duration_s=0.60), "lift command rejected"
    sim.advance(1.5)
    vals = [s.lift_height_mm for s in sim.states]
    h0 = vals[0]
    min_h, end_h = min(vals), vals[-1]
    t90 = next((s.time_s - t_cmd for s in sim.states if s.lift_height_mm <= h0 - 0.9 * (h0 - end_h)), float("nan"))
    return min_h, end_h, end_h - min_h, t90 * 1000.0


def analyze_lift_repeatability(rows: Sequence[Dict[str, str]]) -> List[Dict[str, Any]]:
    """Score 10 docked 64->52 mm (dur=0.60 s) lift lowers against canonical Vector 2.0."""
    states = [r for r in rows if r["event"] == "state"]
    cmds = [r for r in rows if r["phase"] == "docked_lift_repeat" and r["event"] == "cmd_lift_lower"]
    assert len(cmds) == 10, f"expected 10 docked lift lowers, got {len(cmds)}"
    out: List[Dict[str, Any]] = []
    for idx, cmd in enumerate(cmds):
        tc = float(cmd["s"])
        post = [r for r in states if tc <= float(r["s"]) <= tc + 1.5]
        settle = [float(r["lift_mm"]) for r in states if tc + 0.9 <= float(r["s"]) <= tc + 1.5]
        assert len(post) >= 10 and len(settle) >= 3, f"sparse samples on cycle {idx}"
        h0 = float(post[0]["lift_mm"])
        hmin = min(float(r["lift_mm"]) for r in post)
        hend = float(statistics.mean(settle))
        t90 = next((float(r["s"]) - tc for r in post if float(r["lift_mm"]) <= h0 - 0.9 * (h0 - hend)), float("nan"))
        smin, send, sreb, st90 = _sim_lift_lower(h0, idx)
        out.append({
            "cycle": idx, "start_mm": f"{h0:.2f}", "phys_min_mm": f"{hmin:.2f}",
            "phys_end_mm": f"{hend:.2f}", "phys_rebound_mm": f"{hend - hmin:.2f}",
            "phys_t90_ms": f"{t90 * 1000.0:.0f}", "sim_min_mm": f"{smin:.2f}",
            "sim_end_mm": f"{send:.2f}", "sim_rebound_mm": f"{sreb:.2f}", "sim_t90_ms": f"{st90:.0f}",
        })
    return out


def _simulate_tof_command_seq(v2: Dict[str, Any], cmds_asc: Sequence[float],
                              cmds_desc: Sequence[float]) -> List[float]:
    """Replay sequential 0.5 mm set_lift_height commands in canonical Vector 2.0."""
    assert len(cmds_asc) > 0 and len(cmds_desc) > 0, "empty ToF command sequence"
    sim = robot.VectorSim(values=v2, head_deg=0.0, lift_mm=32.0, noise_seed=0)
    sim.has_control = True
    sim._cancelled = False
    out: List[float] = []
    for mm in list(cmds_asc) + list(cmds_desc):
        assert sim.command_lift_height(mm), "sim rejected ToF step lift height"
        sim.advance(0.60)
        out.append(sim.states[-1].lift_height_mm)
    return out


def analyze_tof_shoulder(rows: Sequence[Dict[str, str]]) -> List[Dict[str, Any]]:
    """Score off-dock 0.5 mm ToF lift sweep (45.0..53.5 mm) vs VectorSim + ProxSensor."""
    states = [r for r in rows if r["event"] == "state"]
    pre = [float(r["prox_mm"]) for r in states if r["phase"] == "position_tof" and int(r["found_obj"])]
    assert len(pre) >= 3, "missing pre-sweep wall distance"
    wall_mm = float(statistics.median(pre[-5:]))
    v2 = params.values(params.load(model="vector_2"), {"tof_range_std_fraction": 0.0, "tof_weak_distance_sd_mm": 0.0})
    n_rays = len(prox.ray_directions(v2))
    asc_cmds = [r for r in rows if r["phase"] == "tof_shoulder_asc" and r["event"] == "cmd_lift"]
    desc_cmds = [r for r in rows if r["phase"] == "tof_shoulder_desc" and r["event"] == "cmd_lift"]
    assert len(asc_cmds) == 18 and len(desc_cmds) == 17, "incomplete 0.5 mm ToF scan"
    sim_lhs = _simulate_tof_command_seq(v2, [float(c["detail"].split("=")[1]) for c in asc_cmds],
                                        [float(c["detail"].split("=")[1]) for c in desc_cmds])
    return _score_tof_rows(states, asc_cmds + desc_cmds, sim_lhs, v2, wall_mm, n_rays)


def _score_tof_rows(states: Sequence[Dict[str, str]], cmds: Sequence[Dict[str, str]],
                    sim_lhs: Sequence[float], v2: Dict[str, Any], wall_mm: float,
                    n_rays: int) -> List[Dict[str, Any]]:
    """Build per-step ToF shoulder rows from SDK windows and ProxSensor reads."""
    assert len(cmds) == len(sim_lhs) and wall_mm > 50.0, "mismatched ToF lists"
    out: List[Dict[str, Any]] = []
    for idx, cmd in enumerate(cmds):
        ph = cmd["phase"]
        t0 = float(cmd["s"])
        t1 = float(cmds[idx + 1]["s"]) if (idx + 1 < len(cmds) and cmds[idx + 1]["phase"] == ph) else t0 + 0.62
        win = [r for r in states if r["phase"] == ph and t0 + 0.30 <= float(r["s"]) <= t1 - 0.02]
        assert len(win) >= 1, f"no samples for ToF step {cmd['detail']}"
        lh = float(statistics.mean(float(r["lift_mm"]) for r in win))
        rd = prox.ProxSensor(v2, noise_seed=0).read([wall_mm] * n_rays, lh, 0.0)
        out.append({
            "phase": ph, "cmd_mm": cmd["detail"].split("=")[1], "wall_mm": f"{wall_mm:.1f}",
            "phys_lift_mm": f"{lh:.2f}", "sim_cmd_lift_mm": f"{sim_lhs[idx]:.2f}",
            "phys_prox_mm": f"{statistics.mean(float(r['prox_mm']) for r in win):.2f}",
            "sim_prox_mm": f"{rd.distance_mm:.2f}",
            "phys_q": f"{statistics.mean(float(r['prox_q']) for r in win):.3f}",
            "sim_q": f"{rd.signal_quality:.3f}",
            "phys_fov": f"{statistics.mean(float(r['lift_in_fov']) for r in win):.2f}",
            "sim_fov": int(rd.is_lift_in_fov),
        })
    return out


def _sim_straight_pulse(v2: Dict[str, Any], spd: float, dur: float,
                        volts: float) -> Tuple[float, float, float]:
    """Run one straight wheel pulse on canonical Vector 2.0 at given battery voltage."""
    assert abs(spd) > 0.0 and dur > 0.0 and 3.3 <= volts <= 4.3, "bad straight sim args"
    sim = robot.VectorSim(values=v2, control_level=robot.CONTROL_OVERRIDE, noise_seed=42)
    sim.battery_volts = volts
    sim.has_control = True
    sim._cancelled = False
    sim.set_wheel_motors(spd, spd)
    sim.advance(dur)
    sim.set_wheel_motors(0.0, 0.0)
    sim.advance(0.6)
    x_mm, _, _ = sim.pose_mm()
    s_mid = [0.5 * (s.left_wheel_speed_mmps + s.right_wheel_speed_mmps) for s in sim.states if 0.5 * dur <= s.time_s <= dur]
    s_pk = max(abs(0.5 * (s.left_wheel_speed_mmps + s.right_wheel_speed_mmps)) for s in sim.states)
    return float(np.mean(s_mid)), s_pk, abs(x_mm)


def _zed_delta_eyes(zed: Sequence[Dict[str, Any]], wc: float, ws: float) -> float:
    """Compute ZED eyes planar travel (mm) when >=2 clean frames bracket the pulse."""
    assert ws > wc, "invalid wall bracket"
    zp0 = [z for z in zed if z.get("source") == "eyes" and wc - 0.60 <= z["wall"] <= wc]
    zp1 = [z for z in zed if z.get("source") == "eyes" and ws + 0.20 <= z["wall"] <= ws + 0.80]
    if len(zp0) < 2 or len(zp1) < 2:
        return float("nan")
    dx = statistics.median([z["x_m"] for z in zp1]) - statistics.median([z["x_m"] for z in zp0])
    dy = statistics.median([z["y_m"] for z in zp1]) - statistics.median([z["y_m"] for z in zp0])
    return math.hypot(dx, dy) * 1000.0


def analyze_straight_speeds(rows: Sequence[Dict[str, str]],
                            zed: Sequence[Dict[str, Any]]) -> List[Dict[str, Any]]:
    """Score Visit 2 centerline (40-240 mm/s) and open-table (180-280 mm/s) pulses."""
    states = [r for r in rows if r["event"] == "state"]
    cmds = [r for r in rows if r["event"] == "wheel_cmd"]
    stops = [r for r in rows if r["event"] == "wheel_stop"]
    assert len(cmds) == 20 and len(stops) == 20, f"expected 20 straight pulses, got {len(cmds)}"
    v2 = params.values(params.load(model="vector_2"))
    out: List[Dict[str, Any]] = []
    for cmd, stop in zip(cmds, stops):
        out.append(_score_one_straight(states, zed, v2, cmd, stop))
    return out


def _score_one_straight(states: Sequence[Dict[str, str]], zed: Sequence[Dict[str, Any]],
                        v2: Dict[str, Any], cmd: Dict[str, str],
                        stop: Dict[str, str]) -> Dict[str, Any]:
    """Score one physical straight pulse against ToF, ZED eyes, and Vector 2.0 sim."""
    tc, ts = float(cmd["s"]), float(stop["s"])
    dur = ts - tc
    spd = float(cmd["detail"].split("=")[1].split()[0])
    pre = [r for r in states if tc - 0.35 <= float(r["s"]) <= tc]
    post = [r for r in states if ts + 0.25 <= float(r["s"]) <= ts + 0.75]
    mid = [0.5 * (float(r["wl"]) + float(r["wr"])) for r in states if tc + 0.5 * dur <= float(r["s"]) <= ts]
    assert len(pre) >= 2 and len(post) >= 2 and len(mid) >= 2, f"sparse pulse {cmd['phase']}"
    odo = math.hypot(statistics.median(float(r["x_mm"]) for r in post) - statistics.median(float(r["x_mm"]) for r in pre),
                     statistics.median(float(r["y_mm"]) for r in post) - statistics.median(float(r["y_mm"]) for r in pre))
    pk = max(abs(0.5 * (float(r["wl"]) + float(r["wr"]))) for r in states if tc <= float(r["s"]) <= ts + 0.15)
    is_ctr = cmd["phase"].startswith("center_")
    p0 = [float(r["prox_mm"]) for r in pre if int(r["found_obj"])]
    p1 = [float(r["prox_mm"]) for r in post if int(r["found_obj"])]
    dprox = (statistics.median(p0) - statistics.median(p1)) if (is_ctr and p0 and p1) else float("nan")
    dzed = _zed_delta_eyes(zed, float(cmd["wall_s"]), float(stop["wall_s"])) if is_ctr else float("nan")
    sw_m, sw_pk, sdist = _sim_straight_pulse(v2, spd, dur, 3.7598)
    return {
        "phase": cmd["phase"], "cmd_mmps": f"{spd:+.0f}", "dur_s": f"{dur:.3f}",
        "phys_w_mid_mmps": f"{statistics.mean(mid):+.1f}", "sim_w_mid_mmps": f"{sw_m:+.1f}",
        "phys_w_peak_mmps": f"{pk:.1f}", "sim_w_peak_mmps": f"{sw_pk:.1f}",
        "phys_odo_mm": f"{odo:.1f}", "sim_dist_mm": f"{sdist:.1f}",
        "phys_dprox_mm": f"{dprox:+.1f}", "zed_dx_mm": f"{dzed:.1f}",
    }


def _sim_v2_climb(spd: float, max_dur: float) -> Dict[str, Any]:
    """Run one square reverse climb on canonical Vector 2.0 from clear of the apron."""
    assert spd > 0.0 and 0.0 < max_dur <= 6.0, "bad climb args"
    sim = make_v2_dock_sim(start_docked=True, head_deg=0.0, lift_mm=32.0, noise_seed=42)
    sim.drive_straight(95.0, 40.0)
    sim.advance(0.4)
    autonomy.sync_dock_contact(sim)
    x0 = sim.pose_mm()[0]
    sim.set_wheel_motors(-spd, -spd)
    ticks = min(MAX_SIM_TICKS, int(round(max_dur / sim.dt)))
    for _ in range(ticks):
        sim.step(1)
        autonomy.sync_dock_contact(sim)
        if sim.charger_contact:
            break
    sim.set_wheel_motors(0.0, 0.0)
    sim.advance(0.6)
    autonomy.sync_dock_contact(sim)
    return {"sim_mounted": int(sim.charger_contact), "sim_dx_mm": sim.pose_mm()[0] - x0, "sim_pitch": math.degrees(sim._pitch())}


def analyze_ramp_climbs(rows: Sequence[Dict[str, str]],
                        zed: Sequence[Dict[str, Any]]) -> List[Dict[str, Any]]:
    """Score Visit 3 square-aligned reverse dock climbs against MuJoCo 4.0.1 Vector 2.0."""
    states = [r for r in rows if r["event"] == "state"]
    cmds = [r for r in rows if r["event"] == "wheel_cmd" and r["phase"].startswith("climb_")]
    stops = [r for r in rows if r["event"] == "wheel_stop" and r["phase"].startswith("climb_")]
    ress = [r for r in rows if r["event"] == "climb_result"]
    assert len(cmds) == 4 and len(stops) == 4 and len(ress) == 4, "expected 4 ramp climb attempts"
    out: List[Dict[str, Any]] = []
    for cmd, stop, res in zip(cmds, stops, ress):
        out.append(_score_one_climb(states, zed, cmd, stop, res))
    return out


def _score_one_climb(states: Sequence[Dict[str, str]], zed: Sequence[Dict[str, Any]],
                     cmd: Dict[str, str], stop: Dict[str, str],
                     res: Dict[str, str]) -> Dict[str, Any]:
    """Score one physical dock climb attempt vs ZED dock_x and Vector 2.0 sim."""
    tc, ts = float(cmd["s"]), float(stop["s"])
    tc_w, ts_w = float(cmd["wall_s"]), float(stop["wall_s"])
    spd = abs(float(cmd["detail"].split("=")[1].split()[0]))
    dur = float(cmd["detail"].split("dur=")[1].split()[0])
    sub = [r for r in states if tc - 0.1 <= float(r["s"]) <= ts + 0.5]
    assert len(sub) >= 10, f"sparse states in {cmd['phase']}"
    ws = [0.5 * (float(r["wl"]) + float(r["wr"])) for r in sub]
    t_s = [float(r["s"]) for r in sub]
    odo = sum(0.5 * (ws[k] + ws[k + 1]) * (t_s[k + 1] - t_s[k]) for k in range(len(ws) - 1))
    zp0 = [z for z in zed if tc_w - 0.5 <= z["wall"] <= tc_w + 0.1]
    zp1 = [z for z in zed if ts_w + 0.2 <= z["wall"] <= ts_w + 0.8]
    zdx = (statistics.median([z["dock_x_m"] * 1000.0 for z in zp1])
           - statistics.median([z["dock_x_m"] * 1000.0 for z in zp0])) if (zp0 and zp1) else float("nan")
    parts = dict(kv.split("=") for kv in res["detail"].split() if "=" in kv)
    sim_r = _sim_v2_climb(spd, dur)
    return {
        "phase": cmd["phase"], "cmd_mmps": f"-{spd:.0f}", "dur_s": f"{ts - tc:.2f}",
        "stop_reason": parts["reason"], "phys_mounted": int(parts["plat"]),
        "yaw_end_err_deg": parts["yaw_err"], "phys_odo_mm": f"{odo:+.1f}", "zed_dx_mm": f"{zdx:+.1f}",
        "phys_pitch_min_deg": f"{min(math.degrees(float(r['pitch_rad'])) for r in sub):.2f}",
        "phys_pitch_end_deg": parts["pitch"],
        "sim_mounted": sim_r["sim_mounted"], "sim_dx_mm": f"{sim_r['sim_dx_mm']:+.1f}",
        "sim_pitch_end_deg": f"{sim_r['sim_pitch']:.2f}",
    }


def analyze_native_returns(rows: Sequence[Dict[str, str]]) -> List[Dict[str, Any]]:
    """Measure native drive_on_charger returns from last -5 deg pitch crossing to on_charger bit."""
    states = [r for r in rows if r["event"] == "state"]
    reds = [r for r in rows if r["event"] in ("prep_redock", "command_dock")]
    assert len(reds) == 4, f"expected 4 native dock returns, got {len(reds)}"
    out: List[Dict[str, Any]] = []
    for idx, ev in enumerate(reds):
        t0 = float(ev["s"])
        win = [r for r in states if t0 <= float(r["s"]) <= t0 + 45.0]
        on_i = next((i for i, r in enumerate(win) if int(r["status"]) & ON_CHARGER_BIT), None)
        assert on_i is not None, f"return {idx} missing on_charger flag"
        pre = [i for i in range(on_i) if math.degrees(float(win[i]["pitch_rad"])) > -5.0]
        cr_i = (pre[-1] + 1) if pre else 0
        sub = win[cr_i:on_i + 1]
        t_on = float(win[on_i]["s"])
        tail = [0.5 * (float(r["wl"]) + float(r["wr"])) for r in sub if float(r["s"]) >= t_on - 0.72]
        trav = sum(0.25 * (float(sub[k]["wl"]) + float(sub[k]["wr"]) + float(sub[k + 1]["wl"]) + float(sub[k + 1]["wr"]))
                   * (float(sub[k + 1]["s"]) - float(sub[k]["s"])) for k in range(len(sub) - 1))
        out.append({
            "return_idx": idx + 1, "phase": ev["phase"], "dur_from_5deg_s": f"{t_on - float(win[cr_i]['s']):.2f}",
            "rev_odo_mm": f"{trav:+.1f}", "med_final_720ms_mmps": f"{statistics.median(tail):+.1f}",
            "pitch_at_flag_deg": f"{math.degrees(float(win[on_i]['pitch_rad'])):.2f}",
        })
    return out


def main() -> int:
    """Reproduce all 2026-11-30 workshop Vector 2.0 evidence tables."""
    r1 = load_sdk_rows(HERE / "visit1-lift-tof-sdk.csv")
    r2 = load_sdk_rows(HERE / "visit2-straight-speed-sdk.csv")
    z2 = load_zed_rows(HERE / "visit2-straight-speed-zed.jsonl", min_score=0.55)
    r3 = load_sdk_rows(HERE / "visit3-ramp-square-sdk.csv")
    z3 = load_zed_rows(HERE / "visit3-ramp-square-zed.jsonl", min_score=0.55)
    t_lift = analyze_lift_repeatability(r1)
    t_tof = analyze_tof_shoulder(r1)
    t_spd = analyze_straight_speeds(r2, z2)
    t_rmp = analyze_ramp_climbs(r3, z3)
    t_ret = analyze_native_returns(r3)
    write_csv(HERE / "lift-repeatability.csv", t_lift)
    write_csv(HERE / "tof-shoulder.csv", t_tof)
    write_csv(HERE / "straight-speed-scores.csv", t_spd)
    write_csv(HERE / "ramp-square-scores.csv", t_rmp)
    write_csv(HERE / "native-returns.csv", t_ret)
    print(f"lift={len(t_lift)} tof={len(t_tof)} straight={len(t_spd)} ramp={len(t_rmp)} ret={len(t_ret)}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
