"""Tier 1 (approach to a stationary beacon) simulation traces for the open-loop / LQR / pole-placement comparison.

Runs rover.simulation (nonlinear bicycle plant, sequential acoustic pairs, delay-aware EKF, supervisor)
for the scheduled LQR ('lqi' label in the code) and the pole-placement approach law on the same seeds,
and adds the true open-loop case: from the same initial geometry, a timed straight drive planned from the
nominal start (v_cmd for (1.75 - 1.0)/v_cmd s, omega_cmd = 0, no sensing), with the plant errors measured
on hardware ('open_loop') and with an ideal plant ('open_loop_ideal'). Everything is saved as one long CSV
for Matlab/t1_approach_comparison.m.

    python Tools/t1_approach_sim.py [--config <config.json>] [--seeds 48] [--levels none "s1 measured"]

Defaults: config of the Phase E run that produced fig6/fig7 (drive-on noise model), seeds 3000-3047,
multipath levels 'none' and 's1 measured'. Output: Runs/<date>/<stamp>_t1_approach_sim/{traces.csv, meta.json}.
"""
import argparse
import csv
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from rover.config import create_run, load_config, write_json     # noqa: E402
from rover.phase_e import LEVELS, TIER1_START_M, TIER1_TOLERANCE_M, tier_spec   # noqa: E402
from rover.simulation import geometry, pose_step, run_simulation  # noqa: E402

PE = 'Runs/2026-11-28/20261128T184505_380602Z_phase_e'
FIELDS = ['law', 'level', 'seed', 't', 'rho', 'beta', 'rho_hat', 'beta_hat', 'v', 'steer', 'omega',
          'v_cmd', 'steer_cmd', 'fx', 'fy', 'tx', 'ty', 'mode', 'reason']


def rows_out(law, level, seed, rows, cfg):
    out = []
    for r in rows:
        v, steer = r[5], r[6]
        out.append([law, level, seed, r[0], r[1], r[2], r[3], r[4], v, steer, v*np.tan(steer)/cfg['wheelbase'],
                    r[7], r[8], r[9], r[10], r[11], r[12], r[13], r[14]])
    return out


# True open loop: no sensing, no feedback. A drive planned from the NOMINAL start only: v_cmd for
# T_drive = (TIER1_START_M - 1.0)/v_cmd with omega_cmd = 0, starting when the closed-loop run first tracks.
# Plant errors measured on hardware 29 Nov (Runs/2026-11-29/README.md): speed/odometry scale 0.88-0.96
# (0.93 path-length corrected) and an uncommanded right yaw drift of 1-4 deg/s, drawn once per seed.
OL_PLANT = {'open_loop':       dict(scale=(0.88, 0.96), drift_dps=(1.0, 4.0)),
            'open_loop_ideal': dict(scale=(1.0, 1.0),   drift_dps=(0.0, 0.0))}


def open_loop(rows, cfg, seed, plant, v_cmd):
    """Timed straight drive from the closed-loop run's start geometry; plant errors from OL_PLANT[plant]."""
    offset = float(cfg.get('horn_offset_m', 0.))
    rng = np.random.default_rng(10_000 + seed)                     # same plant draw at every multipath level
    scale = rng.uniform(*OL_PLANT[plant]['scale'])
    drift = -np.radians(rng.uniform(*OL_PLANT[plant]['drift_dps']))   # negative = to the right
    t0 = next((r[0] for r in rows if r[13] == 'TRACK'), rows[0][0])
    t_drive = (TIER1_START_M - 1.0)/v_cmd
    follower = np.zeros(3); target = np.array([rows[0][11], rows[0][12], 0.])
    dt = rows[1][0]-rows[0][0]; out = []
    for r in rows:
        rho, beta = geometry(follower, target, offset)
        on = t0 <= r[0] < t0 + t_drive
        v, w = (scale*v_cmd, drift) if on else (0., 0.)
        mode, reason = ('OPEN', '') if on else (('WAIT', '') if r[0] < t0 else ('STOP', 'timed_drive_end'))
        out.append([r[0], rho, beta, np.nan, np.nan, v, 0., v_cmd if on else 0., 0., follower[0], follower[1],
                    target[0], target[1], mode, reason])
        pose_step(follower, v, w, dt)
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--config', default=str(ROOT/PE/'config.json'))
    p.add_argument('--seeds', type=int, default=48)
    p.add_argument('--ol-speed', type=float, default=0.10, help='open-loop commanded speed [m/s]')
    p.add_argument('--levels', nargs='+', default=['none', 's1 measured'], choices=list(LEVELS))
    a = p.parse_args()
    cfg = load_config(a.config)
    seeds = range(3000, 3000+a.seeds)
    out = create_run('t1_approach_sim', cfg)
    data, summary = [], {}
    for level in a.levels:
        spec, over = tier_spec(1, level)
        for law in ('lqi', 'place'):
            cc = dict(cfg, controller=law, **over); ok = 0
            for s in seeds:
                _, rows = run_simulation(cc, dict(spec), s, True)
                data += rows_out(law, level, s, rows, cc)
                if law == 'lqi':
                    for ol in OL_PLANT:
                        data += rows_out(ol, level, s, open_loop(rows, cc, s, ol, a.ol_speed), cc)
                ok += rows[-1][14] == 'stationary_target_standoff' and abs(rows[-1][1]-1.0) <= TIER1_TOLERANCE_M
            summary[f'{law}|{level}'] = f'{ok}/{len(seeds)}'
            print(f'{level:12s} {law:6s} stand-off within ±{TIER1_TOLERANCE_M} m: {ok}/{len(seeds)}', flush=True)
    with (out/'traces.csv').open('w', newline='') as f:
        w = csv.writer(f); w.writerow(FIELDS); w.writerows(data)
    write_json(out/'meta.json', {
        'config': a.config, 'seeds': [seeds.start, seeds.stop-1], 'levels': a.levels,
        'start_m': TIER1_START_M, 'standoff_m': 1.0, 'tolerance_m': TIER1_TOLERANCE_M,
        'clearance_m': cfg['clearance'], 'horn_offset_m': cfg.get('horn_offset_m', 0.),
        'approach_design': {k: cfg['approach_design'][k] for k in ('range_rate', 'bearing_rate')},
        'max_speed': cfg['max_speed'], 'wheelbase': cfg['wheelbase'], 'dt': cfg['dt'],
        'laws': {'lqi': 'scheduled LQR, k_beta = (a + sqrt(a^2 + g^2 lambda_b^2))/g',
                 'place': 'pole placement, k_beta = (a + lambda_b)/g',
                 'open_loop': f'timed drive, v_cmd {a.ol_speed} m/s for {(TIER1_START_M-1.0)/a.ol_speed:.2f} s, '
                              'omega_cmd = 0, no sensing; measured plant errors',
                 'open_loop_ideal': 'same timed drive, ideal plant (scale 1, no yaw drift)'},
        'open_loop_plant': OL_PLANT, 'open_loop_speed': a.ol_speed,
        'success': summary})
    print('wrote', out)


if __name__ == '__main__':
    main()
