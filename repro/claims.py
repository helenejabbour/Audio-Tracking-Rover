"""Every number the report and the final deck state, with where to regenerate it.

Each claim: id, source document, statement, expected value, tolerance, and an extractor that
pulls the regenerated value out of the run outputs collected by run_all.py (dict `R`).
tol = None means exact match. `note` explains known differences in setup.

Sources
  REPORT = Audio_Tracking_Rover_Progress_Report 3.pdf (final report draft, results generated 15 Nov)
  DECK   = Audio_Tracking_Rover_Final (3).pptx (final presentation)
  LOGS   = hand-taped hardware logs, Runs/2026-11-29/tier1_log.csv and tier1b_log.csv
"""
import numpy as np


def agg(R, run, ctrl, scen, field):
    for row in R[run]['aggregate']:
        if row['controller'] == ctrl and row['scenario'] == scen:
            return row[field]
    raise KeyError(f'{run}: {ctrl}/{scen} missing')


def sens(R, param, value, field):
    for row in R['sensitivity']:
        if row['parameter'] == param and abs(float(row['value']) - value) < 1e-9:
            return float(row[field])
    raise KeyError(f'sensitivity {param}={value} missing')


def t1(R, level, law, field):
    df = R['t1'][level]
    return float(df.loc[df.law == law, field].iloc[0])


def tier(R, key, field):
    return R['phase_e']['tiers'][key][field]


def all_pass(R, ctrl, scens):
    return int(all(agg(R, 'val_sim', ctrl, s, 'practical_tracking_passes') == 12 for s in scens))


INTEGRAL_OK = ['nominal', 'speed_step', 'gentle_turn', 'actuator_mismatch', 'outage']
LQI, PP, BO = 'lqi', 'place', 'bearing_only'
OL, PPL, LQR = 'open loop (timed drive)', 'pole placement', 'scheduled LQR'

CLAIMS = [
    # ---------------- unit tests ----------------
    dict(id='T1', src='REPORT §VIII-A', what='saved Python unit tests all pass', exp=1, tol=None,
         get=lambda R: int(R['tests']['ok'])),
    dict(id='T2', src='REPORT §VIII-A', what='number of unit tests', exp=26, tol=None,
         get=lambda R: R['tests']['ran'], note='suite has grown since 15 Nov; README states 98'),

    # ---------------- report: controller comparison (Config/simulation.json, seeds 3000-3011) -----
    dict(id='R1', src='REPORT abstract, §VIII', what='number of comparison trials', exp=432, tol=None,
         get=lambda R: R['val_sim']['n_trials'], note='code now has a 13th scenario (fringe_room_s1)'),
    dict(id='R2', src='REPORT §VIII-B', what='LQI nominal practical-tracking passes /12', exp=12, tol=None,
         get=lambda R: agg(R, 'val_sim', LQI, 'nominal', 'practical_tracking_passes')),
    dict(id='R3', src='REPORT abstract', what='LQI nominal mean tail range RMSE (m)', exp=0.00409, tol=5e-5,
         get=lambda R: agg(R, 'val_sim', LQI, 'nominal', 'mean_tail_range_rmse_m')),
    dict(id='R4', src='REPORT §VIII-B', what='LQI nominal worst-seed bearing RMS (deg)', exp=0.545, tol=0.005,
         get=lambda R: agg(R, 'val_sim', LQI, 'nominal', 'worst_tail_bearing_rms_deg')),
    dict(id='R5', src='REPORT §VIII-B', what='LQI passes 12/12 in nominal, speed step, turn, actuator mismatch, outage (1 = yes)',
         exp=1, tol=None, get=lambda R: all_pass(R, LQI, INTEGRAL_OK)),
    dict(id='R6', src='REPORT §VIII-B', what='pole placement passes 12/12 in the same five scenarios (1 = yes)',
         exp=1, tol=None, get=lambda R: all_pass(R, PP, INTEGRAL_OK)),
    dict(id='R7', src='REPORT abstract', what='bearing-only baseline nominal passes /12', exp=0, tol=None,
         get=lambda R: agg(R, 'val_sim', BO, 'nominal', 'practical_tracking_passes')),
    dict(id='R8', src='REPORT §VIII-B', what='baseline nominal mean tail range RMSE (m)', exp=0.170, tol=0.0005,
         get=lambda R: agg(R, 'val_sim', BO, 'nominal', 'mean_tail_range_rmse_m')),
    dict(id='R9', src='REPORT §VIII-B', what='stress case: LQI passes /12', exp=11, tol=None,
         get=lambda R: agg(R, 'val_sim', LQI, 'noise_drops_reflections', 'practical_tracking_passes')),
    dict(id='R10', src='REPORT §VIII-B', what='stress case: pole placement passes /12', exp=11, tol=None,
         get=lambda R: agg(R, 'val_sim', PP, 'noise_drops_reflections', 'practical_tracking_passes')),
    dict(id='R11', src='REPORT §VIII-B', what='stress case: LQI mean tail range RMSE (m)', exp=0.121, tol=0.0005,
         get=lambda R: agg(R, 'val_sim', LQI, 'noise_drops_reflections', 'mean_tail_range_rmse_m')),
    dict(id='R12', src='REPORT §VIII-B', what='stress case: LQI worst bearing RMS (deg)', exp=3.11, tol=0.005,
         get=lambda R: agg(R, 'val_sim', LQI, 'noise_drops_reflections', 'worst_tail_bearing_rms_deg')),
    dict(id='R13', src='REPORT §VIII-B', what='stress case: baseline passes /12', exp=10, tol=None,
         get=lambda R: agg(R, 'val_sim', BO, 'noise_drops_reflections', 'practical_tracking_passes')),
    dict(id='R14', src='REPORT §VIII-B', what='stress case: baseline mean tail range RMSE (m)', exp=0.745, tol=0.0005,
         get=lambda R: agg(R, 'val_sim', BO, 'noise_drops_reflections', 'mean_tail_range_rmse_m')),
    dict(id='R15', src='REPORT abstract, §VIII-C', what='20 % gain bias: LQI tail range RMSE (m)', exp=0.241, tol=0.0005,
         get=lambda R: agg(R, 'val_sim', LQI, 'gain_bias_20pct', 'mean_tail_range_rmse_m')),
    dict(id='R16', src='REPORT §VIII-C', what='20 % gain bias: LQI passes /12', exp=0, tol=None,
         get=lambda R: agg(R, 'val_sim', LQI, 'gain_bias_20pct', 'practical_tracking_passes')),
    dict(id='R17', src='REPORT §VIII-C', what='20 % gain bias: baseline passes /12', exp=12, tol=None,
         get=lambda R: agg(R, 'val_sim', BO, 'gain_bias_20pct', 'practical_tracking_passes')),
    dict(id='R18', src='REPORT §VIII-C', what='no-source, 1.2 s and 12.84 s pair period: LQI zero-motion runs (of 36)', exp=36, tol=None,
         get=lambda R: sum(agg(R, 'val_sim', LQI, s, 'zero_motion_runs') for s in ['no_beacon', 'slow_sensor', 'legacy_12s_sensor'])),
    dict(id='R19', src='REPORT §VIII-C', what='stationary mission stand-off passes /12 (LQI label)', exp=12, tol=None,
         get=lambda R: agg(R, 'val_sim', LQI, 'stationary_target', 'stationary_standoff_passes')),
    dict(id='R20', src='REPORT §VIII-C', what='stationary mission: LQI mean final range error (m)', exp=0.060, tol=0.0005,
         get=lambda R: float(np.mean([r['steady_range_error_m'] for r in R['val_sim']['individual']
                                      if r['controller'] == LQI and r['scenario'] == 'stationary_target']))),
    dict(id='R21', src='REPORT §VIII-C', what='stationary mission: worst bearing RMS (deg)', exp=2.74, tol=0.005,
         get=lambda R: agg(R, 'val_sim', LQI, 'stationary_target', 'worst_tail_bearing_rms_deg')),
    dict(id='R22', src='REPORT §VIII-C', what='stationary mission: minimum range (m)', exp=1.243, tol=0.0005,
         get=lambda R: agg(R, 'val_sim', LQI, 'stationary_target', 'minimum_range_m')),
    dict(id='R23', src='REPORT §VIII-C', what='clearance violations, all comparison trials', exp=0, tol=None,
         get=lambda R: sum(r['clearance_violations'] for r in R['val_sim']['aggregate'])),
    dict(id='R24', src='REPORT §VIII-E', what='LQI nominal trials meeting original O3 (settling+overshoot)', exp=0, tol=None,
         get=lambda R: agg(R, 'val_sim', LQI, 'nominal', 'O3_passes')),
    dict(id='R25', src='REPORT Eq. 24', what='LQI gain K[0,0]', exp=-0.668891, tol=5e-7, get=lambda R: R['gain_sim'][0][0]),
    dict(id='R26', src='REPORT Eq. 24', what='LQI gain K[0,3]', exp=-0.107705, tol=5e-7, get=lambda R: R['gain_sim'][0][3]),
    dict(id='R27', src='REPORT Eq. 24', what='LQI gain K[1,1]', exp=-0.402206, tol=5e-7, get=lambda R: R['gain_sim'][1][1]),
    dict(id='R28', src='REPORT Eq. 24', what='LQI gain K[1,2]', exp=-0.186979, tol=5e-7, get=lambda R: R['gain_sim'][1][2]),
    dict(id='R29', src='REPORT §VII-A', what='slowest closed-loop pole |z|', exp=0.993433, tol=5e-7, get=lambda R: R['poles_sim'][-1]),

    # ---------------- report: sensitivity (seeds 4000-4005) ----------------
    dict(id='S1', src='REPORT §VIII', what='sensitivity study size (trials)', exp=78, tol=None,
         get=lambda R: R['sensitivity_n'], note='sweep extended since 15 Nov (186 trials on 20 Nov, 252 now); the swept values the report cites are unchanged'),
    dict(id='S2', src='REPORT §VIII-D', what='horn width 25 deg: worst bearing RMS (deg)', exp=0.329, tol=0.0005,
         get=lambda R: sens(R, 'horn_sigma_deg', 25, 'worst_tail_bearing_rms_deg')),
    dict(id='S3', src='REPORT §VIII-D', what='horn width 160 deg: worst bearing RMS (deg)', exp=7.44, tol=0.005,
         get=lambda R: sens(R, 'horn_sigma_deg', 160, 'worst_tail_bearing_rms_deg')),
    dict(id='S4', src='REPORT §VIII-D', what='0.50 s capture gap: passes /6', exp=0, tol=None,
         get=lambda R: int(sens(R, 'pair_gap_s', 0.5, 'passes'))),
    dict(id='S5', src='REPORT §VIII-D', what='0.50 s capture gap: mean tail range RMSE (m)', exp=0.177, tol=0.0005,
         get=lambda R: sens(R, 'pair_gap_s', 0.5, 'mean_tail_range_rmse_m')),
    dict(id='S6', src='REPORT §VIII-D', what='amplitude noise 0.2-5 counts: all 24 trials pass', exp=24, tol=None,
         get=lambda R: int(sum(sens(R, 'amplitude_noise_counts', v, 'passes') for v in (0.2, 0.8, 2.0, 5.0)))),

    # ---------------- report: legacy static-log replay ----------------
    dict(id='P1', src='REPORT §IX-A', what='legacy static log: packets', exp=5, tol=None, get=lambda R: R['replay']['rows']),
    dict(id='P2', src='REPORT §IX-A', what='legacy static log: accepted measurements', exp=0, tol=None, get=lambda R: R['replay']['accepted']),
    dict(id='P3', src='REPORT §IX-A', what='legacy static log: non-zero commands', exp=0, tol=None, get=lambda R: R['replay']['nonzero_commands']),

    # ---------------- archived 20 Nov reference run with the MEASURED sensor values -------------
    dict(id='M1', src='Runs/README (20 Nov ref.)', what='measured-sensor config: LQI nominal passes /12', exp=0, tol=None,
         get=lambda R: agg(R, 'val_meas', LQI, 'nominal', 'practical_tracking_passes'),
         note='not in the report: with measured sensor values no controller tracks (supervisor HOLD)'),
    dict(id='M2', src='Runs/README (20 Nov ref.)', what='measured-sensor config: passes over all trials', exp=0, tol=None,
         get=lambda R: sum(r['practical_tracking_passes'] for r in R['val_meas']['aggregate'])),

    # ---------------- deck: structure and design (Phase E, Config/measured_config_motor.json) ---------
    dict(id='D1', src='DECK slide 10', what='a = v0/d* (1/s)', exp=0.129, tol=0.0005, get=lambda R: R['phase_e']['a']),
    dict(id='D2', src='DECK slide 11', what='lambda_min(Wo) at v0 = 0.18 m/s', exp=0.42, tol=0.005,
         get=lambda R: R['phase_e']['structure_at_v0']['wo_min']),
    dict(id='D3', src='DECK slide 11', what='ranks ctrb/obsv at v0 = 0 (encoded 22)', exp=22, tol=None,
         get=lambda R: int(10 * R['phase_e']['structure_v0_0']['rank_ctrb'] + R['phase_e']['structure_v0_0']['rank_obsv'])),
    dict(id='D4', src='DECK slide 24 (O5)', what='LQI range-loop phase margin (deg)', exp=47.8, tol=0.05,
         get=lambda R: R['phase_e']['margins_lqi'][0]['pm_deg']),
    dict(id='D5', src='DECK slide 24 (O5)', what='LQI bearing-loop phase margin (deg)', exp=59.6, tol=0.05,
         get=lambda R: R['phase_e']['margins_lqi'][1]['pm_deg']),
    dict(id='D6', src='DECK slide 24 (O5)', what='LQI delay margin beyond T_eff (s)', exp=1.23, tol=0.005,
         get=lambda R: R['phase_e']['margins_lqi'][0]['dm_s']),
    dict(id='D7', src='DECK slide 24 (O5)', what='approach LQR worst bearing PM (deg), claim ">= 48"', exp=48, tol=0.5,
         get=lambda R: R['phase_e']['approach']['LQR (lqi)']['worst_bearing']['pm_deg']),
    dict(id='D8', src='DECK slide 24 (O5)', what='approach LQR min GM (dB), claim ">= 9.4"', exp=9.4, tol=0.05,
         get=lambda R: R['phase_e']['approach']['LQR (lqi)']['min_gm_db']),
    dict(id='D9', src='DECK slide 24 (O5)', what='approach LQR min delay margin (s), claim ">= 1.02"', exp=1.02, tol=0.005,
         get=lambda R: R['phase_e']['approach']['LQR (lqi)']['min_dm_s']),
    dict(id='D10', src='DECK slide 24 (O1)', what='following settles behind d* (m), Tier 3 LQI no multipath', exp=0.11, tol=0.005,
         get=lambda R: tier(R, '3|lqi|none', 'mean_range_error_m')),

    # ---------------- deck slide 19: Tier 1 approach simulation, 48 seeds ----------------
    dict(id='D11', src='DECK slide 19', what='no multipath: open-loop successes /48', exp=44, tol=None, get=lambda R: int(t1(R, 'none', OL, 'successes'))),
    dict(id='D12', src='DECK slide 19', what='no multipath: pole-placement successes /48', exp=48, tol=None, get=lambda R: int(t1(R, 'none', PPL, 'successes'))),
    dict(id='D13', src='DECK slide 19', what='no multipath: scheduled-LQR successes /48', exp=48, tol=None, get=lambda R: int(t1(R, 'none', LQR, 'successes'))),
    dict(id='D14', src='DECK slide 19', what='no multipath: open-loop final range error (cm)', exp=10.3, tol=0.05, get=lambda R: 100 * t1(R, 'none', OL, 'final_range_err_m')),
    dict(id='D15', src='DECK slide 19', what='no multipath: pole-placement final range error (cm)', exp=6.6, tol=0.05, get=lambda R: 100 * t1(R, 'none', PPL, 'final_range_err_m')),
    dict(id='D16', src='DECK slide 19', what='no multipath: scheduled-LQR final range error (cm)', exp=6.8, tol=0.05, get=lambda R: 100 * t1(R, 'none', LQR, 'final_range_err_m')),
    dict(id='D17', src='DECK slide 19', what='no multipath: scheduled-LQR final |bearing| (deg)', exp=1.1, tol=0.05, get=lambda R: t1(R, 'none', LQR, 'final_abs_bearing_deg')),
    dict(id='D18', src='DECK slide 19', what='open-loop final |bearing| (deg)', exp=28.0, tol=0.05, get=lambda R: t1(R, 'none', OL, 'final_abs_bearing_deg')),
    dict(id='D19', src='DECK slide 19', what='measured multipath: pole-placement successes /48', exp=30, tol=None, get=lambda R: int(t1(R, 's1 measured', PPL, 'successes'))),
    dict(id='D20', src='DECK slide 19', what='measured multipath: scheduled-LQR successes /48', exp=34, tol=None, get=lambda R: int(t1(R, 's1 measured', LQR, 'successes'))),
    dict(id='D21', src='DECK slide 19', what='measured multipath: pole-placement final |bearing| (deg)', exp=21.1, tol=0.05, get=lambda R: t1(R, 's1 measured', PPL, 'final_abs_bearing_deg')),
    dict(id='D22', src='DECK slide 19', what='measured multipath: scheduled-LQR final |bearing| (deg)', exp=21.7, tol=0.05, get=lambda R: t1(R, 's1 measured', LQR, 'final_abs_bearing_deg')),

    # ---------------- hardware: recomputed from the taped logs ----------------
    dict(id='H1', src='Runs/2026-11-29 README', what='Tier 1 hardware: LQR successes (of 7)', exp=5, tol=None, get=lambda R: R['hw']['t1_lqr_k']),
    dict(id='H2', src='Runs/2026-11-29 README', what='Tier 1 hardware: baseline successes (of 3)', exp=3, tol=None, get=lambda R: R['hw']['t1_bo_k']),
    dict(id='H3', src='DECK slide 24 (O3)', what='hardware "settling" 27.3 s', exp=27.3, tol=0.05, get=lambda R: R['hw']['t1_lqr_tstop'],
         note='LQR-only mean time-to-stop is 26.3 s; 27.3 s is the mean of all 10 runs incl. baseline; time-to-stop is not 2 % settling'),
    dict(id='H4', src='DECK slide 22', what='Tier 1 control error sd (rho_hat_stop - 1), m', exp=0.04, tol=0.005, get=lambda R: R['hw']['t1_ctrl_sd']),
    dict(id='H5', src='DECK slide 22', what='Tier 1 acoustic ranging error sd (rho - rho_hat_stop), m', exp=0.18, tol=0.005, get=lambda R: R['hw']['t1_sens_sd']),
    dict(id='H6', src='Runs/2026-11-29 README', what='Tier 1b: within ±0.10 m (of 5)', exp=4, tol=None, get=lambda R: R['hw']['t1b_k']),
    dict(id='H7', src='Runs/2026-11-29 README', what='Tier 1b: mean final range − 1.0 m', exp=-0.084, tol=0.0005, get=lambda R: R['hw']['t1b_mean']),
    dict(id='H8', src='Runs/2026-11-29 README', what='Tier 1b: sd of final range (m)', exp=0.083, tol=0.0005, get=lambda R: R['hw']['t1b_sd']),
]

# Stated in the deck but produced by no script or log committed to the repository (checked 2 Dec 2026).
UNTRACEABLE = [
    ('DECK slide 24 (O3)', 'simulated 2 % settling 8.6 s (no noise) / 9.9 s (with noise)',
     'rover.validate computes settling per trial (nominal LQI never reaches the 2 % band, 0/12 O3 passes); '
     'the 30 Nov MATLAB log (Runs/2026-11-30/.../matlab_log.txt) reports 2 % settling = Inf for every O3 case'),
    ('DECK slide 24 (O3)', 'hardware 27.3 s vs 9.2 s simulated', '9.2 s not found; nearest is the Tier 1 sim stop time 8.85 s (LQR) / 8.92 s (PP)'),
    ('DECK slide 24 (O4)', 'no clearance violation in 576 runs, closest 0.51 m',
     'no committed run has 576 trials; closest approach in the Tier 1 sim is 0.528 m (LQR) / 0.587 m (PP), s1 multipath'),
    ('DECK slide 24 (O2)', 'with noise: 17 deg stop, 23-38 deg following', 'not checked by this harness; look in Phase E tiers 1-3 bearing RMS'),
    ('REPORT App. A', 'evidence runs 20261115T163143_..._validation / _sensitivity / _replay',
     'not in the repository (earliest committed runs are 20 Nov); the 20 Nov reference runs use the measured sensor config'),
]
