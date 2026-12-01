# Vector 2.0 Workshop Discrepancy Captures (`2026-11-30`)

Three guarded physical visits on a Vector 2.0 robot with synchronized external ZED 2 stereo tracking targeting four remaining discrepancies in canonical MuJoCo 4.0.1 (`model="vector_2"`):

1. **Docked lift settle repeatability (`visit1`, `n = 10`):** Repeated `64 -> 52 mm` (`duration = 0.60 s`) docked lowers.
2. **Incremental lift deadband & ToF shoulder (`visit1`, `0.5 mm` steps):** Off-dock `45.0 -> 53.5 -> 45.0 mm` lift sweeps facing a flat stationary target (`111.0 mm`).
3. **High-speed straight pulses & tread slip (`visit2`, `40–280 mm/s`):** Centerline pulses (`40–240 mm/s` fwd/rev) and open-table pulses (`180–280 mm/s` fwd/rev).
4. **Square-aligned ramp climbs & native dock returns (`visit3`, `−25..−70 mm/s`):** Controlled reverse dock climbs after yaw alignment (`±4°`), plus four native `drive_on_charger()` returns.

No Light Cube was connected or used. All five output CSVs leave simulator physics untouched.

---

## Key Findings

### 1. Docked Lift Lowering Repeatability (`lift-repeatability.csv`)

Every physical `64 -> 52 mm` (`duration = 0.60 s`) lower undershot and rebounded, whereas canonical MuJoCo 4.0.1 (`vector_2` docked scene) monotonically damped to a single constant height:

| Metric | Physical (`n = 10`) | Canonical `vector_2` Sim |
|---|---|---|
| Undershoot rebounds | `10 / 10` (`+1.21` to `+3.45 mm`) | `0 / 10` (`0.00 mm`) |
| Minimum lift height | `48.53–49.22 mm` | `51.64 mm` |
| Settled height (`0.9–1.5 s`) | `49.74–51.98 mm` | `51.64 mm` |
| `t90` settle time | `652–960 ms` | `640 ms` |

### 2. Incremental `0.5 mm` Lift Deadband & ToF Crossbar Shoulder (`tof-shoulder.csv`)

- **Firmware `~5 mm` incremental deadband:** After reaching `45.02 mm` on the initial `32 -> 45.0 mm` command, ten consecutive `+0.5 mm` steps (`45.5..50.0 mm`) remained pinned at `45.07 mm` (`prox = 30.00 mm, q = 15.6–15.9`). At `50.5 mm`, the lift jumped `4.8 mm` in one stroke to `49.81 -> 49.92 mm`; all remaining ascending steps (`51.0..53.5 mm`) and all 17 descending steps (`53.0..45.0 mm`) remained pinned at `49.92 mm`. Canonical `VectorSim(model="vector_2")` tracks every `0.5 mm` increment continuously (`45.42..53.36 -> 44.73 mm`).
- **ToF crossbar edge (`49.92 mm` vs `111.0 mm` wall):** Across the stationary `49.92 mm` plateau (`24` steps), physical `prox_mm` averaged `40.1 mm` (`39.00–41.33 mm`, `prox_q = 1.243–1.252`), whereas `ProxSensor(v2)` at `49.92 mm` predicts `32.00 mm` (`prox_q = 0.461`).

### 3. Straight Speed Envelope `40–280 mm/s` (`straight-speed-scores.csv`)

Replayed against canonical `VectorSim(model="vector_2")` at the visit's undocked voltage (`3.7598 V`):

| Phase | Cmd (`mm/s`) | Dur (`s`) | Phys `w_mid` | Sim `w_mid` | Phys `w_peak` | Sim `w_peak` | Phys odo (`mm`) | Sim dist (`mm`) | Phys `Δprox` (`mm`) | ZED `Δx` (`mm`, `score≥0.55`) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `center_40_fwd/rev` | ±40 | 0.527 / 0.536 | +25.3 / −25.6 | ±27.0 | 31.5 / 30.0 | 35.0 | 12.4 / 13.3 | 13.0 / 13.4 | +1.5 / −7.0 | nan |
| `center_80_fwd/rev` | ±80 | 0.465 / 0.482 | +66.0 / −66.5 | +66.0 / −71.0 | 74.5 / 71.5 | 77.0 | 30.0 / 33.2 | 30.1 / 31.3 | +14.0 / −13.0 | nan |
| `center_120_fwd/rev` | ±120 | 0.412 / 0.416 | +108.8 / −106.2 | ±105.0 | 114.5 / 112.0 | 120.0 | 41.8 / 40.9 | 43.2 / 43.8 | +17.0 / −17.0 | 10.4 / 13.0 |
| `center_160_fwd/rev` | ±160 | 0.367 / 0.343 | +149.3 / −136.7 | +146.3 / −127.7 | 155.5 / 155.0 | 162.0 | 54.7 / 58.8 | 53.4 / 50.0 | +25.0 / −29.0 | nan |
| `center_200_fwd/rev` | ±200 | 0.299 / 0.295 | +193.8 / −170.7 | ±151.0 | 197.5 / 195.0 | 202.0 | 53.6 / 64.2 | 55.6 / 54.6 | +31.0 / −31.5 | 3.9 / nan |
| `center_240_fwd/rev` | ±240 | 0.239 / 0.256 | +229.8 / −192.5 | +121.0 / −184.5 | 239.0 / 233.5 | 230.0 | 68.3 / 67.2 | 52.9 / 56.7 | +48.0 / −43.0 | nan |
| `open_180_fwd/rev` | ±180 | 0.487 / 0.483 | +172.9 / −171.1 | ±180.0 | 177.5 / 175.0 | 187.0 | 76.2 / 76.2 | 83.8 | — | — |
| `open_200_fwd/rev` | ±200 | 0.446 / 0.462 | +192.4 / −190.2 | ±192.5 | 193.5 / 195.5 | 209.0 | 82.0 / 85.5 | 86.1 / 89.3 | — | — |
| `open_240_fwd/rev` | ±240 | 0.444 / 0.413 | +236.0 / −235.8 | +231.8 / −226.3 | 238.5 / 239.5 | 250.0 | 104.8 / 114.2 | 104.6 / 97.1 | — | — |
| `open_280_fwd/rev` | ±280 | 0.383 / 0.401 | +256.7 / −255.3 | ±228.0 | 261.0 / 258.0 | 250.0 / 253.0 | 108.9 / 107.8 | 90.7 / 94.5 | — | — |

- **Physical straight ceiling (`261.0 mm/s` peak):** At `280 mm/s` commanded on the open desk (`3.7598 V`), Vector 2.0 sustained `+256.7 / −255.3 mm/s` mid-pulse (`261.0 / 258.0 mm/s` peak), outrunning both the Vector 1.0 `235.5–238.7 mm/s` ceiling and canonical `vector_2` simulation (`228.0 mm/s` mid, `250.0–253.0 mm/s` peak at `3.7598 V`).
- **Desk slip & ZED dropouts:** Front ToF `Δprox` across `120–240 mm/s` pulses (`17.0–48.0 mm`) sits well below encoder odometry (`40.9–68.3 mm`). High close-range stereo disparity (`x_m ~ 117–144 mm`) caused ZED `score >= 0.55` bracket dropouts (`nan`) on several short pauses.

### 4. Ramp Climbs & Native Returns (`ramp-square-scores.csv`, `native-returns.csv`)

| Phase | Cmd (`mm/s`) | Dur (`s`) | Stop reason | Phys mounted | `yaw_end` err (`deg`) | Phys odo (`mm`) | ZED `Δdock_x` (`mm`) | Phys pitch min → end | Sim mounted / `Δx` / pitch |
|---|---:|---:|---|---:|---:|---:|---:|---|---|
| `climb_25` | −25 | 2.92 | `yaw_guard` | 0 | 12.23 | −61.6 | nan | −13.05° → −12.76° | `1` / −83.4 / −8.49° |
| `climb_30` | −30 | 2.57 | `yaw_guard` | 0 | 11.10 | −64.2 | −28.5 | −12.94° → −12.36° | `1` / −84.0 / −8.46° |
| `climb_50` | −50 | 2.22 | `timeout` | 0 | −0.46 | −96.3 | nan | −16.33° → −11.15° | `1` / −86.3 / −8.32° |
| `climb_70` | −70 | 1.32 | `yaw_guard` | 0 | 16.38 | −73.3 | −21.0 | −14.29° → −11.51° | `1` / −88.8 / −8.18° |

- **Aligned `−50 mm/s` climb stall vs. sim mount:** On `climb_50`, the robot remained squarely aligned (`yaw_end = −0.46°`) for the full `2.22 s` pulse (`−96.3 mm` encoder travel), climbed the apron crest (`−16.33°` min pitch, settling at `−11.15°`), and still stopped short of the charger pins (`phys_mounted = 0`), whereas canonical `vector_2` mounted at `−86.3 mm` (`−8.32°`). `climb_25`, `climb_30`, and `climb_70` triggered the `>10°` yaw guard mid-ramp (`11.10–16.38°`), cleanly halting before any apron side-drop.
- **Native `drive_on_charger()` consistency:** All 4 native dock returns crossed `-5°` pitch and asserted `on_charger` in `2.58–2.83 s` with `−75.7` to `−77.9 mm` reverse encoder travel, `−29.8` to `−32.0 mm/s` median final `720 ms` backing speed, and `−10.47°` to `−11.56°` pitch at contact.

---

## Reproduce

```bash
python3 evidence/workshop-drive-ramp-20261130/analyze.py
```

Reads the six capture files (`visit1-lift-tof-{sdk.csv,zed.jsonl}`, `visit2-straight-speed-{sdk.csv,zed.jsonl}`, `visit3-ramp-square-{sdk.csv,zed.jsonl}`) and writes [lift-repeatability.csv](lift-repeatability.csv), [tof-shoulder.csv](tof-shoulder.csv), [straight-speed-scores.csv](straight-speed-scores.csv), [ramp-square-scores.csv](ramp-square-scores.csv), and [native-returns.csv](native-returns.csv).
