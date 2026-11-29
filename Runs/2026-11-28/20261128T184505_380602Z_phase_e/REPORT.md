# Phase E results (20261128T184505_380602Z_phase_e)

Config `Config/measured_config_motor.json` (amplitude_noise 1.9, measured speed table, provisional lags/braking). Operating point d* = 1.4 m, v0 = 0.18 m/s, a = v0/d* = 0.129 1/s, T_m = 0.483 s, pair gap 0.405 s, information delay T_eff = 0.49 s.

| Figure | Question | Answer |
|---|---|---|
| [1](fig1_structure.png) | Controllable/observable at our operating point? | Yes (ranks 3/3), but λmin(Wo) = 0.42: ε is only seen through β' = aε with a = 0.13; at v0 = 0 both ranks drop to 2. |
| [2](fig2_bandwidth.png) | How fast may the loop be? | ωn ≲ 0.3 rad/s. LQI: crossover 0.68/0.60 rad/s, PM 48/60°, delay margin 1.23/1.72 s beyond T_eff, disk α 0.81/1.01. |
| [3](fig3_poles.png) | Separation of controller and observer? | Observer |z| per T_m: 0.78, 0.78, 0.84, 0.92, 0.92. |
| [4](fig4_governor.png) | Why can O1 fail with an integrator? | The safety governor caps speed; O1 holds only left of the knee, which moves right as σρ falls. |
| [5](fig5_traces.png) | What does multipath do? | Noise is filtered; the slowly varying room bias steers the follower off and out of the calibrated window. |
| [6](fig6_tiers.png) | Which demo is feasible? | Tier 1 100/100/75 %, Tier 2 LQI 100/75/0 %, Tier 3 LQI 100/6/0 % (none / horn12 target / s1). |

## O5 (revised): margins of the sampled MIMO loop

Loop-at-a-time at the plant input, state feedback with actuator lags and T_eff. G(s) = diag(−1/s, −(s+a)/s²) and K is block-diagonal, so the two loops are exactly decoupled and loop-at-a-time margins equal the multiloop ones.

| Design | Loop | ωc [rad/s] | PM [°] | Delay margin beyond T_eff [s] | Disk α | Disk GM [dB] | Disk PM [°] |
|---|---|---|---|---|---|---|---|
| LQI | range | 0.68 | 48 | 1.23 | 0.81 | ±7.5 | ±44 |
| LQI | bearing | 0.60 | 60 | 1.72 | 1.01 | ±9.7 | ±54 |
| pole placement | range | 0.75 | 45 | 1.05 | 0.74 | ±6.8 | ±41 |
| pole placement | bearing | 0.73 | 50 | 1.20 | 0.85 | ±7.9 | ±46 |
| LQI, no information delay | range | 0.68 | 66 | 1.70 | 1.29 | ±13.4 | ±66 |
| LQI, no information delay | bearing | 0.60 | 76 | 2.19 | 1.54 | ±17.7 | ±75 |

## Gains

LQI K (rows δv, ω; cols e, β, ε, ∫e): `[[-0.6689, -0.0, 0.0, -0.1077], [-0.0, -0.4021, -0.1615, -0.0]]`
Pole placement K: `[[-0.7394, 0.0, 0.0, -0.1325], [0.0, -0.9625, 0.3416, 0.0]]`

Cross-check in MATLAB: `addpath('Matlab'); rover_reference_design('Runs/2026-11-28/20261128T184505_380602Z_phase_e')`.

## Tier outcomes (mean over seeds)

| Tier, controller, multipath | Success | Range error [m] | Bearing RMS [°] | TRACK |
|---|---|---|---|---|
| 1, lqi, none | 100 % | 0.06 ± 0.02 | — | — |
| 1, lqi, horn12 target | 100 % | 0.06 ± 0.05 | — | — |
| 1, lqi, s1 measured | 75 % | -0.00 ± 0.17 | — | — |
| 1, place, none | 100 % | 0.06 ± 0.02 | — | — |
| 1, place, horn12 target | 100 % | 0.07 ± 0.05 | — | — |
| 1, place, s1 measured | 69 % | 0.01 ± 0.16 | — | — |
| 1, bearing_only, none | 100 % | 0.03 ± 0.02 | — | — |
| 1, bearing_only, horn12 target | 100 % | 0.05 ± 0.06 | — | — |
| 1, bearing_only, s1 measured | 81 % | -0.03 ± 0.15 | — | — |
| 2, lqi, none | 100 % | 0.09 ± 0.01 | 2.6 | 0.98 |
| 2, lqi, horn12 target | 75 % | 0.11 ± 0.02 | 15.5 | 0.98 |
| 2, lqi, s1 measured | 0 % | 1.26 ± 0.97 | 31.5 | 0.62 |
| 2, place, none | 100 % | 0.09 ± 0.01 | 1.3 | 0.98 |
| 2, place, horn12 target | 88 % | 0.11 ± 0.01 | 12.9 | 0.98 |
| 2, place, s1 measured | 0 % | 0.90 ± 0.58 | 27.2 | 0.67 |
| 2, bearing_only, none | 100 % | 0.06 ± 0.00 | 1.5 | 0.98 |
| 2, bearing_only, horn12 target | 94 % | 0.06 ± 0.02 | 12.1 | 0.98 |
| 2, bearing_only, s1 measured | 0 % | 0.60 ± 0.58 | 25.6 | 0.71 |
| 3, lqi, none | 100 % | 0.11 ± 0.01 | 2.3 | 0.98 |
| 3, lqi, horn12 target | 6 % | 1.54 ± 2.37 | 21.0 | 0.82 |
| 3, lqi, s1 measured | 0 % | 7.42 ± 1.17 | 27.4 | 0.22 |
| 3, place, none | 100 % | 0.12 ± 0.01 | 2.0 | 0.98 |
| 3, place, horn12 target | 0 % | 1.73 ± 2.27 | 15.7 | 0.80 |
| 3, place, s1 measured | 0 % | 7.41 ± 1.07 | 28.7 | 0.23 |
| 3, bearing_only, none | 100 % | 0.08 ± 0.01 | 1.8 | 0.98 |
| 3, bearing_only, horn12 target | 38 % | 0.58 ± 1.36 | 12.4 | 0.92 |
| 3, bearing_only, s1 measured | 0 % | 5.92 ± 2.08 | 25.4 | 0.35 |

16 seeds per cell; multipath levels: none; horn12 target (fringe 0.07, room 10°); s1 measured (fringe 0.144, room 23°, range: 8 % pose-to-pose and the 28 Nov range-law table). Tier 1: start 1.75 ± 0.1 m, β0 within ±15°; success = stand-off latched within 60 s at |ρ − 1.0| ≤ 0.2 m, no clearance violation. Tier 1 range error = final true range − 1.0 m (mean ± sd).

## Tier 1 approach law on the LTV model ([7](fig7_approach.png))

Stationary beacon, small β: $\dot e = -v$, $\dot\beta = a(t)\beta - g(t)\omega$ with $a = v/\rho$, $g = 1+\ell/\rho$ (horn offset ℓ = 0.13 m); open-loop unstable bearing pole, $\Phi_{\beta\beta}(t,t_0) = \rho(t_0)/\rho(t)$. LQR per channel ($q/r = \lambda^2$): $v = \lambda_\rho e$, $\omega = (a + \sqrt{a^2+g^2\lambda_\beta^2})\beta/g$, so $\dot\beta = -\sqrt{a^2+g^2\lambda_\beta^2}\,\beta$ (exponentially stable at rate ≥ λβ for any a(t)). Pole placement: $\omega = (a+\lambda_\beta)\beta/g$. Baseline (`bearing_only`): constant speed, fixed bearing gain 0.6, range used only for the stop.

**O5** (progress report: PM ≥ 45°, GM ≥ 6 dB with the delay; revised: delay margin ≥ T_eff = 0.49 s), checked at every point of the fastest approach v = min(v_max, k_ρ(ρ − 1)) from the stand-off to the start, with the provisional actuator lags and with them ×1.5. Design rule: largest λβ meeting it → **0.6** (config: 0.6).

| Law | k_ρ | k_β along the approach | Range PM, GM, DM | Worst bearing PM, GM, DM | O5 (lags ×1 / ×1.5) |
|---|---|---|---|---|---|
| legacy fixed | 0.80 | 1.00–1.00 | 57°, 9.8 dB, 1.26 s | 42°, 7.1 dB, 0.68 s | no / no |
| pole placement | 0.90 | 0.53–0.69 | 53°, 8.8 dB, 1.05 s | 50°, 10.3 dB, 1.18 s | yes / yes |
| LQR (lqi) | 0.90 | 0.60–0.77 | 53°, 8.8 dB, 1.05 s | 48°, 9.4 dB, 1.02 s | yes / yes |

## Chapter 6 figures (lecture format)

| Figure | Shows |
|---|---|
| [C1](c1_lqr_effect_of_R.png) | LQR trade-off: peak speed command 0.53 / 0.20 / 0.09 m/s for R ×0.1 / ×1 / ×10 (limit 0.02). |
| [C2](c2_lqr_root_locus.png) | Closed-loop poles vs ρ (R = ρ R_design). |
| [C3](c3_lqr_vs_lqi.png) | 0.05 m/s target speed step: LQR offset 0.102 m, LQI 3.1e-05 m. |
| [C4](c4_lqe_tuning.png) | LQE: Kalman gain and estimates for V ×0.01 / ×1 / ×100; ε error minimised at V ≈ 178× for this gentle target. |
| [C5](c5_lqg.png) | LQG (LQI + Kalman at T_m): after 10 s, range within 0.56 m, bearing within 12°. |

Continuous LQI gain (scipy CARE, MATLAB `lqi` convention z' = −e): `[[-0.6776, -0.0, -0.0, 0.1095], [-0.0, -0.4082, -0.1734, 0.0]]`.
