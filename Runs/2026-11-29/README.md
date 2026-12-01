# Runs, 29 Nov 2026 (rover1, living room): Tier 1 hardware session

All times UTC. Beacon wide16 (`multitone_2500-6250Hz_16.wav`) at **volume 80 %**, gain trimmer mid, blanking firmware. Pi on the HAT battery, laptop charger unplugged. Config: `/home/pi/rover1_trial.json`, a copy of `Config/measured_config.json` with the hardware flags set plus the bearing zero and $K$ of each block below. Each run's own `config.json` is the exact config it ran with. Short IDs are `<HHMMSS>`.

This copy was made with `tar --exclude=source_snapshot`. The code is identified by `manifest.json` (SHA-256 per source file, `git_head` = `fe48447`). Empty, aborted, invalid and excluded runs are kept out of the repository; each is listed below with its reason. The tape ground truth is in [`tier1_log.csv`](tier1_log.csv).

Protocol and prediction were fixed before the session. Start: horn pivot 1.75 m from the speaker, β = 0. Success: STOP `stationary_target_standoff` within 60 s, taped final range 0.8–1.2 m (pivot to speaker centre along the floor), and no contact.

## 1. Bearing zero and range check at a moved spot (09:54–10:21), spot abandoned

The speaker and tape had been shifted relative to nearby furniture to make room for the ±40° T2 positions.

| Run | Setup | A | $\hat\rho$ ($K$ 67.4) | Bearing error |
|---|---|---|---|---|
| `095445` | 1.75 m, β = 0, motors off | 57.5 | 0.98 m (−44 %) | −2.6° |
| `095531` | 1.0 m, β = 0, motors off | 73.8 | 0.73 m (−27 %) | +13.3° |
| `102139_live` | T2 lifted at 1.5 m | – | 1.10–1.37 m | – |

- **Range law collapsed:** $n_{\text{eff}} = \ln(73.8/57.5)/\ln 1.75 \approx 0.45$, against 1.01 at the A2 spot. The flatter decay comes from the room's reflected field, not the beacon level (pp 914–1066, no clipping).
- **T2 here latched the stand-off at 25.5 s** with the speaker at 1.5 m, so the right-turn and mute checks never ran. Its 33 `notvalid` pairs are the SNR gate during the mute.

## 2. A2 spot restored, calibration (10:49–10:50)

| Run | ρ (m) | A | Bearing error before | After the rezero, with $K$ 74.1 |
|---|---|---|---|---|
| `104956` | 1.75 | 40.4 | −28.4° | $\hat\rho$ 1.48 m, −3.0° |
| `105037` | 1.00 | 59.9 | −21.1° | $\hat\rho$ 1.00 m, +4.3° |

- **Bearing zero:** b = −25.4° (`rezero_bin_model.py`, both captures).
- **Range:** $K$ 67.4 → 74.1, so that $\hat\rho$ = 1.00 m at the 1.0 m mark. $n$ stays at 1.
- **Shape:** $n_{\text{eff}} \approx 0.70$ between the marks, the reverberant floor beyond 1.5 m.

## 3. T2 at the A2 spot (`110100`), lifted, speaker at 1.75 m

- **Passed:** forward drive, left and right signs, stop on loss of measurements, restart. Confirmed on video.
- **Lifted bias:** +16 to +24° at boresight.
- **Dropouts:** with the speaker 40° left the offset reached about 37°, beyond `bearing_domain_deg` = 30°. That caused repeated `measurement_timeout` (test geometry, not a fault).

## 4. Tier 1, block A: 10:50 calibration (runs 1–6)

| Run | Folder | Law | STOP | Final range | $\hat\rho$ at STOP | Result |
|---|---|---|---|---|---|---|
| 1 | `110705` | L | 5.7 s | 1.35 m | 1.04 | ✗ range |
| 2 | `111704` | L | 16.2 s | 1.10 m | 1.06 | ✓ |
| 3 | `113033` | B | 49.6 s | 0.90 m | 1.02 | ✓ |
| 4 | `123420` | L | 20.6 s | 0.94 m | 0.94 | ✓ |
| 5 | `124139` | L | 37.1 s | 0.85 m | 0.93 | ✓ |
| 6 | `125132` | B | 26.1 s | 0.83 m | 1.02 | ✓ |

- **Run 1 is an early latch.** $\hat\rho$ read 1.00–1.04 m for 50 s at rest, motors off, at a taped 1.35 m. That's a local amplitude excess of about 33 %.
- **Battery:** one LED was very low at run 5. `throttled=0x50000` (under-voltage and throttling at some point since boot, not current).

## 5. Equipment deviation and horn refit (12:56–13:15)

- **Batteries were swapped after run 6.** The next two starts are invalid:
  - `125602`: never acquired.
  - `125818` (original run 7): $\hat\rho$ 2.1–2.4 m, so no STOP. The 60 s limit stopped it at 0.58 m.
- **Cause:** the **horn had fallen off its servo** and the **speaker was below 80 %**. Both runs are excluded.
- **Refit:** the horn was refitted straight, with its screw, while held at servo centre (`D1`, `P0`).

## 6. Tier 1, block B: horn refitted, pre-refit calibration (run 7)

| Run | Folder | Law | STOP | Final range | $\hat\rho$ at STOP | Result |
|---|---|---|---|---|---|---|
| 7 | `131533` | L | 21.9 s | 0.80 m | 1.02 | ✓ (lower edge) |

At rest the bearing error was about +27°: the stale rezero applied to the refitted horn.

## 7. Recalibration after the refit (13:22)

| Run | ρ (m) | A | Bearing error before | After the rezero, with $K$ 69.3 |
|---|---|---|---|---|
| `132213` | 1.75 | 40.2 | −45.2° | $\hat\rho$ 1.39 m, −7.8° |
| `132254` | 1.00 | 55.4 | −24.8° | $\hat\rho$ 1.00 m, +12.5° |

- **New values:** b = −37.3° from a freshly rebuilt trial config, and $K$ = 69.3.
- **Why the offset isn't about 0°:**
  - The base `bin_model` already read −14 to −25° on 28 Nov afternoon, after the change from volume 20 % to 80 %, trimmer mid and the blanking firmware. Per-tone intercepts depend on SNR.
  - The refit adds roughly one spline tooth.

## 8. Tier 1, block C: recalibrated (runs 8–10)

| Run | Folder | Law | STOP | Final range | $\hat\rho$ at STOP | Result |
|---|---|---|---|---|---|---|
| 8 | `132524` | L | 29.4 s | 1.23 m | 0.99 | ✗ range |
| 9 | `133000` | B | 13.7 s | 1.10 m | 1.01 | ✓ |
| 10 | `133905` | L | 53.1 s | 0.90 m | 1.04 | ✓ |

## 9. Horn-centre test (13:43–13:44), 1.0 m, β = 0, motors off

| Run | $\varphi_c$ | A | $\hat\rho$ | Bearing error |
|---|---|---|---|---|
| `134344` | −20° | 53.7 | 0.92 m | +19.6° |
| `134407` | 0° | 57.5 | 0.95 m | +15.0° |
| `134430` | +20° | 51.7 | 1.08 m | +11.0° |

- **Slope** $s = \partial\varepsilon/\partial\varphi_c \approx -0.22$. With the horn following the estimate, the fixed point is $(\beta + \varepsilon_0)/(1-s)$, so the horn loop **damps** the bias. Horn-angle feedback is not the cause.
- **The closed-loop bias depends on body pose.** At rest the error was +12 to +97° in 8 of 10 runs, and the rover usually ended yawed left with the speaker on its right.
  - The `bin_model` was trained only by rotating the horn on a fixed body (20 Nov B0: β = 0, $\varphi_c$ −30…+20°).
  - It never saw the body rotate or translate. The held-out body-rotated poses (E3) were already 27.6° RMS, max 56°.

## Results (as-reported sequence, primary)

| Law | k/n | 95 % CI | Predicted | Final range − 1.0 m | Predicted | Time to stop (mean) | Predicted |
|---|---|---|---|---|---|---|---|
| LQR (`lqi`) | **5/7** | 29–96 % | 71 % | +0.02 ± 0.21 m | +0.07 ± 0.23 | 26.3 s | ≈ 10 s |
| Baseline (`bearing_only`) | **3/3** | 29–100 % | 69 % | −0.06 ± 0.14 m | +0.04 ± 0.24 | 29.8 s | ≈ 11 s |

- **Error split, all 10 runs:**
  - Control ($\hat\rho_{\text{stop}} - 1.0$): sd **0.04 m**.
  - Acoustic ranging ($\rho_{\text{true}} - \hat\rho_{\text{stop}}$): sd **0.18 m**.
  - So the controller stops where it believes 1.0 m is, and the sensing sets the spread.
- **Time to stop is 2.5–3× the prediction.** The causes are dropouts (`measurement_timeout` → ACQUIRE) from the bearing bias: the horn centre clips at +20°, then the ±30° angular gate and the SNR gate reject pairs.

## Excluded drives (not in the repository)

| Folder | What | Operator's reason |
|---|---|---|
| `112625` | B, interrupted at 4.2 s while driving | procedural abort |
| `123825` | L from the 1.75 m mark, STOP at 9.6 s ($\hat\rho$ 1.07), not taped | start error (unspecified) |
| `123947` | L, started at the `123825` stop pose, never moved | start error |
| `130738` | L from the 1.75 m mark after the refit, STOP at 4.5 s ($\hat\rho$ 1.02), not taped | start error (unspecified) |
| `133500` | L from the 1.75 m mark, STOP at 2.6 s ($\hat\rho$ 1.03), not taped | start error (unspecified) |
| `133702` | L, first $\hat\rho$ 0.76 m (off the mark), never moved | start error |
| `125602`, `125818` | horn detached and speaker below 80 % | equipment deviation |
| `063800`, `063846`, `104940`, `113204`, `130916`, `131430` | empty, pre-session, link failure or interrupted at < 0.3 s | – |

**Sensitivity:** `123825`, `130738` and `133500` each started from the 1.75 m mark and latched early. From commanded travel (offset +0.18 ± 0.07 m against the 11 taped runs), their final ranges would be about 1.4–1.7 m. Counted as trials, the LQR result would be 5/10 (95 % CI 19–81 %; $P(X \le 5 \mid p = 0.71) = 0.13$), and early latches at 1.4–1.7 m would occur in 4 of 10 LQR drives.

## 10. Bearing recalibration and Tier 1b (15:43–17:21)

Capture split and prediction pre-registered before the session (split encoded in `Tools/bcal_sets.py`). Speaker at A2, volume 80 %, trimmer untouched, Pi on the HAT battery.

**First pass (15:43–16:19, superseded but kept).** 26 captures `154333`–`161929`: the full 19-pose grid plus an axis profile. They were superseded by a restart at 16:26 (battery swap and horn refit). They are kept because they carry the axis profile. A drop of A after 16:09 was first read as a level step. Repeats at 1.75 m (40.4 at 10:50, 38.7 at 16:10, 39.2 at 16:44) refuted that: the drop was spatial. The old battery did raise N (1.3–1.4, against 1.12–1.16 after the swap).

**Axis profile, β = 0, φ = 0 (A median):**

| ρ (m) | 1.0 | 1.2 | 1.5 | 1.6 | 1.75 | 2.0 |
|---|---|---|---|---|---|---|
| A | 56–58 | 41 | 53–59 (3 captures, 2 sessions) | 38.5 | 39–40 | 41 |

- Beyond 1.2 m, A sits on a plateau of about 40, apart from a narrow hotspot at 1.5 m (< 0.2 m wide).
- Clipping depends on the horn angle, not on level: about 0.3 % of pairs at φ = 0 against 2.2 % at φ = −30/+20. That points to servo current transients.

**Restart set (16:26–16:44):** 19 captures `162635`–`164408`, the pre-registered split of 11 fit, 5 validate and 3 fold.
- `163133` (empty failed attempt) and `163746` (clip 7.5 %, retaken as `164041`) are excluded.
- **Data repair:** 6 `bins.csv` headers (`162635`, `162738`, `163310`, `163555`, `163809`, `164041`) had index column names, because the firmware `C2` line was never received (a `collect.py` handshake race). They were renamed to the wide16 Hz names. The tone set is compile-time (`TONE_K`), so the data rows are unchanged. The originals are in `bins_header_original.txt`, with a note in `header_repair.txt`.

**Bearing fit `164946_bearing_cal`** (per-tone; stdout in `fit_stdout.txt`):
- **Gate (holdout, |β| = 20, n 5): rms 19.2°**, bias +3.7°, max 37.2°. Train (n 11): rms 9.1°. Per-pair sd is about 1.5°.
- Above 15°, so the pre-registered prediction is **2–3 of 5**.
- The +47° rest bias of the 20 Nov model is gone. The remaining error depends on the pose: the tone ratios depend on body yaw, not only on $e = \beta - \varphi$.
- About 60 % of the weight sits on 3.5–4.0 kHz. The 5.25–5.75 kHz tones have negative κ.

**Range law** (`Tools/fit_range_law.py --power-law`):
- $K$ = 71.05, $n$ = **0.51**, inside the 0.3–1.2 gate.
- ln err −0.02 and +0.10 at 1.0 m, **−0.25** and −0.04 at 1.5 m, **+0.21** at 1.75 m. That fails the ±0.10 check, and the failure is **disclosed** rather than corrected.
- Direct-plus-diffuse fit: $K$ 57.4, $R$ 32.4, $r_c$ = **1.44 m**.

**Odometry floor test** (`165255`, `165457`, `target_profile`):
- 0.48 m forward with about 20° of right turn at 0.10 m/s; 0.42 m with about 10° at 0.06 m/s.
- Corrected to path length, the scale is **0.93** (0.98 and 0.88 for the two tests).
- Open-loop right yaw drift is about 1–4°/s.

**Secondary prediction, written before run 1:** if the 1.5 m hotspot drives failures, failed runs stop at 1.4–1.6 m or end below 0.9 m.

### Tier 1b results (as reported, primary)

Start at 1.75 m, β = 0; LQI; config `/home/pi/rover1_tier1b.json` (its copy is in each run's `config.json`). Log: `tier1b_log.csv`.

| Run | Folder | STOP | Final range | $\hat\rho$ at STOP | Pairs accepted | Result |
|---|---|---|---|---|---|---|
| 1 | `165757` | 58.1 s | 0.90 m | 1.12 | 22/118 | ✓ (boundary) |
| 2 | `171251` | 55.4 s | 0.97 m | 0.76 | 18/118 | ✓ |
| 3 | `171509` | 14.0 s | 0.94 m | 0.94 | 77/122 | ✓ |
| 4 | `171709` | 12.8 s | 0.78 m | 1.00 | 104/121 | ✗ overshoot |
| 5 | `171913` | 15.7 s | 0.99 m | 1.17 | 84/117 | ✓ |

- **4/5 within ±0.10 m** (95 % CI 28–99 %), no contact. This beats the pre-registered 2–3/5. Tier 1 scored 5/10 by the same rule.
- **Final range − 1.0 m: −0.084 ± 0.083 m.** All five ended short.
- **Error split:**
  - Control ($\hat\rho_{\text{stop}} - 1.0$): −0.003 ± 0.163 m.
  - Sensing ($\rho_{\text{true}} - \hat\rho_{\text{stop}}$): −0.081 ± 0.187 m.
  - The final positions (sd 0.08 m) are tighter than $\hat\rho$ at STOP (sd 0.16 m). The sensing sd is unchanged from Tier 1's 0.18 m, so the ranging itself did not improve.
- **How each run latched** (traced in `commands.csv`):
  - Runs 3 and 4 latched inside the accept band, as designed: $\hat\rho$ 0.94 and 1.00 at the decision, taped 0.94 and 0.78.
  - Runs 1 and 5 latched on the cycle limit with $\hat\rho$ still at 1.11 and 1.15, taped 0.90 and 0.99.
  - Run 2 latched on a low outlier: $\hat\rho$ 0.77, taped 0.97.
  - So part of the tight final spread comes from the bounded pause–creep loop, not from averaging over the approach.
  - The filter's odometry scale (0.93) was optimistic: these runs covered 0.60–0.89 of their commanded travel.
- **Against Tier 1:**
  - 4/5 vs 5/10: Fisher exact p = 0.58.
  - Final spread 0.083 m vs 0.186 m: F-test one-sided p = 0.07 (95 % CI of the Tier 1b sd: 0.05–0.24 m).
  - Consistent with an improvement, not demonstrated with n = 5.
- **Secondary prediction:** the one failure overshot (below 0.9 m). No run latched early at the 1.5 m hotspot.
- **Time to stop:**
  - Runs 1–2 took 55–58 s. 96–100 of their 118 pairs were rejected, mostly `outside_range_calibration` (per-pair $\hat\rho$ outside [0.75, 2.5] m; $n$ = 0.51 doubles the amplitude noise in ln ρ) and `outside_angular_calibration`.
  - Runs 3–5 took 13–16 s.
- **Nose direction and video:** not recorded.

### Non-starts (operator decision; not in the repository)

| Folder | What | Operator's reason |
|---|---|---|
| `170252` | drove about 0.2 m commanded, `measurement_timeout` at 1.9 s, ended at 2.2 s, no STOP, not taped | non-start |
| `171012` | ended at 0.1 s, 0 packets, never moved | non-start |
| `171031` | drove about 1.35 m commanded, 3 pauses at $\hat\rho$ 1.10, `measurement_timeout` during the 3rd pause → ACQUIRE, ended at 19.0 s, no STOP, not taped | non-start |
| `171235` | ended at 0.15 s, 0 packets, never moved | non-start |

**Sensitivity:** `170252` and `171031` started from the 1.75 m mark and drove. Using the taped-to-commanded travel ratio of runs 1–5 (0.60–0.89), `171031` would have ended at about 0.55–0.94 m. Counted as trials, both would be fails (no STOP), and the result would be **4/7** (95 % CI 18–90 %).
