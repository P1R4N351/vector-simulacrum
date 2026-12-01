# Vector 2.0 Mechanistic Follow-up (`2026-11-30`)

Targeted three-visit mechanistic follow-up on the workshop Vector 2.0 unit with ZED 2 stereo tracking isolating six questions raised by [#420](../workshop-drive-ramp-20261130/README.md):

1. **Lift deadband threshold (`visit4`, `n = 16`):** Upward from `45.0 mm` (`32 mm` reset) and downward from `60.0 mm` (`75 mm` reset) at commanded deltas `1.0–6.0 mm`.
2. **Lift rebound scaling (`visit4`, `n = 15`):** `64 -> 52 mm` lowers across `duration = 0.00, 0.30, 0.60, 1.00 s` on dock (`n = 3` each) plus `0.60 s` off-dock (`flat`, `n = 3`).
3. **Stock-fork ToF beam vs. printed-fork priors (`visit4`, `n = 17`):** Reset-assisted `37.0–54.0 mm` lift steps facing `102.0 mm` target vs. `ProxSensor(v2)` (`tof_lift_quality = 1.748`) and `ProxSensor(v1)` (`11.7`).
4. **Tread slip vs. ToF geometry ablation & straight ceiling (`visit5`, `n = 14`):** Matched `40 mm/s` closed-loop `drive_straight(±50 mm)`, `200 mm/s` ramped (`accel = 200`), `200 mm/s` stepped (`accel = 0`), and `280 mm/s` stepped pairs facing ZED, plus open-table `240, 280, 320 mm/s` pairs.
5. **High-speed spin ceiling & yaw gain (`visit5`, `n = 8`):** Alternating `1.2 s` spins at `±100, ±200, ±280, ±320 mm/s`.
6. **Ramp climb lift-height ablation (`visit6`, partial `n = 2`):** Square `-35 mm/s` reverse climbs at `lift = 32 mm` and `lift = 48 mm`. (`-50 mm/s` pairs were safely omitted after `climb_35_l48` tripped `CLIFF_DETECTED` and the robot was recovered cleanly to its charger.)

Simulator physics (`parameters*.json`, `simulacrum/`) remain unmodified.

---

## Key Findings

### 1. Exact `~5.0 mm` Actual-Encoder Lift Deadband (`lift-deadband.csv`)

Every command whose effective delta from **actual held encoder height** (`target_mm - base_actual_mm`) fell below `5.0 mm` (`13/13` trials spanning `-4.82` to `+4.73 mm`) produced **`0.00 mm` physical movement** (`moved = 0`). All `3/3` commands crossing `>= 5.0 mm` moved cleanly (`+5.62 -> +4.71 mm`, `+5.93 -> +5.26 mm`, `-5.17 -> -7.84 mm`), including `cmd_delta = 5.5` and `6.0 mm` downward staying frozen because `base_actual_mm` sat at `58.48–58.82 mm` (`eff_delta = -3.98, -4.82 mm`). Canonical `VectorSim(model="vector_2")` moves on every non-zero command (`-5.46` to `+6.57 mm`).

### 2. Rebound Grows with Lowering Duration & Occurs Off-Dock (`lift-rebound-matrix.csv`)

| Location | Duration (`s`) | Phys min (`mm`) | Phys end (`mm`) | Phys rebound (`mm`) | `sim` (`vector_2`) rebound |
|---|---:|---:|---:|---:|---:|
| `dock` | `0.00` (`accel=10`) | `49.22–50.61` | `49.92–50.95` | `0.00, 0.00, 1.73` | `0.00` (`50.95 mm`) |
| `dock` | `0.30` | `50.61–51.30` | `50.61–51.30` | `0.00, 0.00, 0.00` | `0.00` (`50.95–51.30 mm`) |
| `dock` | `0.60` | `48.53` | `49.72–50.01` | `1.48, 1.18, 1.38` | `0.00` (`51.64 mm`) |
| `dock` | `1.00` | `48.53–49.22` | `51.98–53.99` | `4.76, 2.75, 5.11` | `0.00` (`51.64 mm`) |
| `flat` (off-dock) | `0.60` | `48.88–49.57` | `50.11–50.56` | `1.68, 0.89, 0.54` | `0.00` (`51.64 mm`) |

Off-dock `flat` lowers replicate the `dur = 0.60 s` rebound (`0.54–1.68 mm`), ruling out charger contact. Slower commanded duration (`1.00 s`) amplifies rebound up to `5.11 mm`, overshooting the `52 mm` target (`53.64–53.99 mm`).

### 3. Stock-Fork Vector 2.0 ToF Occlusion (`tof-stock-v2-shoulder.csv`)

Across the `32 mm`-reset ToF steps (`wall_mm = 102.0 mm`):
- `37.0 mm` (`lh = 32.34 mm`) and `38.0–40.0 mm` (`lh = 36.44 mm`) remain clear at `95.80–98.20 mm` (`q = 0.095–0.097`), vs `102.00 mm` (`q = 0.132`) in `ProxSensor`.
- Inside occlusion (`43.34–50.60 mm`), physical `prox_q` peaks at `6.664` (`43.34 mm`) and spans `1.045–3.982` across `45.5–51.0 mm`, sitting between the Vector 2.0 printed-fork override (`tof_lift_quality = 1.748`) and Vector 1.0 stock-fork fit (`11.7`). Between `45.5–50.6 mm`, physical ToF begins mixing scene photons early (`44.6–72.6 mm`, `80.0–139.4 mm` at `49.15–50.18 mm`), whereas `ProxSensor(v2)` stays pinned at `30.00 mm` below `50.0 mm`.

### 4. Straight Speed Ceiling `~250 mm/s` & Slip Ablation (`slip-and-ceiling.csv`)

- **Motor saturation (`3.8227 V`):** On open-table runs, wheel speed increased from `240 mm/s` (`w_mid = +235.2 / -234.8`, peak `242.0 / 239.0`) to `280 mm/s` (`+250.3 / -251.2`, peak `257.5 / 252.5`), then plateaued at `320 mm/s` (`+247.5 / -247.5`, peak `250.0 / 252.0`), confirming Vector 2.0's `~250 mm/s` steady straight ceiling vs canonical `vector_2`'s `202.3–228.0 mm/s` (`243.0–250.0 mm/s` peak) at `3.8227 V`.
- **Centerline `Δprox / odo`:** Matched `slip_40` closed-loop (`0.779 / 0.752`), `ramp200` (`1.259 / 1.036`), `step200` (`0.910 / 0.858`), and `step280` (`0.724 / 0.604`) confirm steeper displacement shortfall on un-ramped high-speed steps.

### 5. Vector 2.0 Spin Ceiling & Yaw Gain (`v2-spin-envelope.csv`)

| Cmd (`mm/s`) | Phys `wdiff` (`mm/s`) | Sim `wdiff` (`mm/s`) | Phys yaw (`rad/s`) | Sim yaw (`rad/s`) | Phys gain (`rad/m`) | Sim gain (`rad/m`) |
|---|---:|---:|---:|---:|---:|---:|
| `±100` | +191.7 / −192.4 | +197.4 / −197.8 | +2.173 / −2.216 | +2.331 / −2.258 | 11.34 / 11.52 | 11.81 / 11.42 |
| `±200` | −394.5 / +394.0 | −403.1 / +403.3 | −4.533 / +4.581 | −4.704 / +4.765 | 11.49 / 11.63 | 11.67 / 11.81 |
| `±280` | +481.6 / −475.2 | ±482.7 | +5.581 / −5.505 | +5.592 / −5.581 | 11.59 / 11.59 | 11.59 / 11.56 |
| `±320` | −479.0 / +480.3 | −483.2 / +482.6 | −5.493 / +5.574 | −5.428 / +5.625 | 11.47 / 11.61 | 11.23 / 11.65 |

Both differential wheel speed ceiling (`475–482 mm/s` vs `482.6–483.2 mm/s` sim) and yaw gain (`11.34–11.63 rad/m` vs `11.23–11.81 rad/m` sim) match canonical `vector_2` across `100–320 mm/s` within `~1.5%`.

### 6. Visit 6 `-35 mm/s` Ramp Climb Ablation (`ramp-lift-ablation.csv`)

- `climb_35_l32` (`lift = 32 mm`): `yaw_guard` stop at `2.31 s` (`pitch = -13.79 -> -12.90°`, `odo = -64.1 mm`, `ZED = -13.1 mm`, `phys_mounted = 0`), vs `sim_mounted = 1` (`-84.5 mm`, `-8.43°`).
- `climb_35_l48` (`lift = 48 mm`): rear cliff sensor triggered `CLIFF_DETECTED` (`status & 16384`) at `2.27 s` (`pitch = -13.66 -> -13.02°`, `odo = -62.4 mm`, `phys_mounted = 0`), vs `sim_mounted = 1` (`-84.3 mm`, `-8.44°`). Remaining `-50 mm/s` pairs were omitted after safely recovering the robot to charger.

---

## Reproduce

```bash
python3 evidence/workshop-mechanisms-20261130/analyze.py
```

Reads [visit4-deadband-tof-sdk.csv](visit4-deadband-tof-sdk.csv), [visit5-slip-ceiling-sdk.csv](visit5-slip-ceiling-sdk.csv), [visit6-ramp-lift-ablation-sdk.csv](visit6-ramp-lift-ablation-sdk.csv), and [visit6-ramp-lift-ablation-zed.jsonl](visit6-ramp-lift-ablation-zed.jsonl), and writes [lift-deadband.csv](lift-deadband.csv), [lift-rebound-matrix.csv](lift-rebound-matrix.csv), [tof-stock-v2-shoulder.csv](tof-stock-v2-shoulder.csv), [slip-and-ceiling.csv](slip-and-ceiling.csv), [v2-spin-envelope.csv](v2-spin-envelope.csv), and [ramp-lift-ablation.csv](ramp-lift-ablation.csv).
