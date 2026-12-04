# 4 Dec 2026: rover1 acoustic demo (`rover.demo`)

Run folders written by `python3 -m rover.demo run` on rover1. **Folder names are in the Pi's local time (UTC+2)**, not UTC (`time.strftime` in `rover/demo.py`). Each folder has `demo_config.json` (the full configuration used), `cycles.csv` (one row per sweep / tracking pair / move) and `summary.json` (outcome).

Modes: `demo` = run (stop, sweep, move), `demo_cont` = `run --continuous` (fixed beacon, drives while tracking), `demo_cruise` = `run --cruise` (follow mode, never stops to sweep). Calibration for the session: `Config/demo_cal.json` (A_stop 67.91 at 0.30 m, A_far 24.04 at 1.00 m, range exponent 0.863, 0.106 m/s forward at PWM 50).

Outcomes are the program's own (`arrived` = loudness reached 0.9 × A_stop); the final distance to the beacon was not taped. `travel_m` is commanded stop-and-go travel. Runs before 17:14 report 0.00 m when interrupted (bug fixed in `085cb86`), and continuous/cruise driving while tracking is not included in `travel_m`.

## Block 1: before the steering trim (trim 0, 13:33–15:32)

| Run | Mode | Outcome | Sweeps | Travel m | Time s | Notes |
|---|---|---|---|---|---|---|
| 20261204T133302_demo_cruise | cruise | interrupted | – | – | 58 | |
| 20261204T133556_demo_cruise | cruise | interrupted | – | – | 200 | |
| 20261204T134520_demo | run | no_signal | 8 | 1.00 | 90 | |
| 20261204T142303_demo | run | interrupted | – | – | 64 | |
| 20261204T142829_demo | run | arrived | 12 | 2.51 | 141 | |
| 20261204T143105_demo | run | – | – | – | – | empty `summary.json`, no cycles (aborted) |
| 20261204T143729_demo | run | – | – | – | – | empty `summary.json`, no cycles (aborted) |
| 20261204T144513_demo | run | no_signal | 20 | 3.88 | 241 | |
| 20261204T145839_demo | run | travel_limit | 18 | 3.78 | 220 | |
| 20261204T151932_demo_cont | continuous | arrived | 9 | 1.53 | 117 | |
| 20261204T152303_demo | run | arrived | 23 | 5.15 | 283 | |
| 20261204T153105_demo | run | interrupted | – | – | 79 | |
| 20261204T153231_demo | run | arrived | 3 | 0.55 | 36 | |

## Block 2: steering trim +2.6 and +5.3, `--start-m` straight leg (15:46–16:36)

| Run | Mode | Trim | start_m | Outcome | Sweeps | Travel m | Time s |
|---|---|---|---|---|---|---|---|
| 20261204T154623_demo | run | +2.6 | – | interrupted | – | – | 184 |
| 20261204T155501_demo | run | +2.6 | 2.0 | arrived | 16 | 2.53 | 187 |
| 20261204T160511_demo_cont | continuous | +2.6 | 2.0 | arrived | 1 | 1.63 | 32 |
| 20261204T161004_demo_cont | continuous | +2.6 | 3.2 | arrived | 11 | 3.34 | 153 |
| 20261204T163242_demo_cont | continuous | +5.3 | 2.0 | no_signal | 6 | 1.30 | 61 |
| 20261204T163602_demo_cont | continuous | +5.3 | 2.0 | arrived | 5 | 2.27 | 95 |

Drive tests the same afternoon (`drive-test`, not logged as runs): trim +2.6 with the right-side preload bent a 5 s, 53 cm straight drive 14 cm to the right (constant arc, about 7° of wheel angle); trim **+10** drove straight. Stored in `Config/demo_cal.json`.

## Block 3: trim +10, far phase keeps the start heading (16:55–17:01)

| Run | Mode | Outcome | Sweeps | Time s | Notes |
|---|---|---|---|---|---|
| 20261204T165525_demo | run | interrupted | – | 89 | |
| 20261204T170148_demo | run | interrupted | 5 | 65 | Far bearings +18, −1, −32, −40 (unsure), +56 (past edge) over 1.4 m straight; loudness fell 14.5 → 11.0–13.6 while driving: start aim off, beacon passed on the left. Motivated the far guards. |

## Block 4: trim +10, run-mode far guards (17:12–17:34)

Code `085cb86`: falling-loudness turn, blind leg limited to 1.05 m (`blind_max`), far bearings used when 3 clear sweeps agree.

| Run | Outcome | Sweeps | Travel m | Time s | Guards fired |
|---|---|---|---|---|---|
| 20261204T171231_demo | interrupted | – | – | 74 | |
| 20261204T171512_demo | interrupted | 7 | 1.92 | 97 | blind_max |
| 20261204T171725_demo | interrupted | 14 | 2.18 | 171 | |
| 20261204T172410_demo | interrupted | 1 | 0.35 | 16 | |
| 20261204T172456_demo | interrupted | 20 | 5.51 | 256 | blind_max |
| 20261204T173013_demo | interrupted | 7 | 2.45 | 94 | blind_max |
| 20261204T173405_demo | interrupted | 5 | 1.75 | 65 | blind_max |

## Block 5: continuous and cruise with best-guess / most-confident fusion (17:36–19:21)

| Run | Mode | PWM creep/fast | Outcome | Sweeps (usable) | Tracking pairs | Time s | Notes |
|---|---|---|---|---|---|---|---|
| 20261204T173650_demo_cont | continuous | 30/50 | interrupted | 2 (2) | 1 | 24 | |
| 20261204T173834_demo_cont | continuous | 30/50 | interrupted | 3 (3) | 0 | 37 | far phase as stop-and-go 15 cm best-guess steps (`af7456b`); replaced by continuous driving in `7d3d59d` |
| 20261204T174718_demo_cont | continuous | 30/50 | interrupted | 1 (0) | 0 | 17 | |
| 20261204T174931_demo_cont | continuous | 30/50 | interrupted | 14 (11) | 31 | 229 | |
| 20261204T182842_demo_cont | continuous | 30/50 | interrupted | 14 (14) | 58 | 294 | |
| 20261204T183726_demo_cruise | cruise | 30/50 | no_signal | 32 (25) | 105 | 558 | 7.21 m commanded |
| 20261204T185007_demo_cont | continuous `--sweep-moving` | 35/70 | travel_limit | 22 (9) | 42 | 305 | **creeping sweeps 3/16 usable (0–4 valid pairs of 12), standing sweeps 6/6 (9–12 valid)**; clipping ≤ 8 pairs, so failures are the capture quality check (motor noise), not clipping |
| 20261204T185753_demo_cruise | cruise | 35/70 | interrupted | 4 (4) | 33 | 98 | |
| 20261204T192102_demo_cruise | cruise | 35/70 | interrupted | 37 (35) | 95 | 603 | |

## Not kept

Three `demo_cont` folders with `demo_config.json` only (stopped at the start prompt before Enter): 174006, 184953, 190056.
