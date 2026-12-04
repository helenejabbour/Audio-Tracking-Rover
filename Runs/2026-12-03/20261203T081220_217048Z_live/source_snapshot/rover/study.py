"""Following study on the MEASURED parameters: controller variants x scenarios x seeds, with plots.

    python -m rover.study                                   # defaults: measured_config_motor.json, target 0.10 m/s
    python -m rover.study --target-speed 0.18 --seeds 12
    python -m rover.study --variants bearing_only lqi lqi_ff_hold --seed-start 5000   # held-out seeds

Writes Runs/<date>/<stamp>_study/ with:
    summary.csv, individual.csv     pass counts and per-seed metrics (every seed, failures included)
    fig_pass_matrix.png             pass rate per variant x scenario (infeasible scenarios hatched)
    fig_rmse.png                    tail range RMSE distribution per scenario
    trace_<scenario>.png            true range, bearing, speed command and mode for one seed, all variants
    paths_<scenario>.png            global paths of target and followers for that seed
    config.json, manifest.json      exact configuration and source hashes

Scenarios are defined relative to the target speed vt. The controller's design/assumed speed is
nominal_speed = vt unless a scenario says otherwise, and the controller is never told the target's motion.
A scenario is INFEASIBLE when the target ever needs more than 95 % of the follower's realizable top speed;
it is still simulated and reported, but marked, because no controller can pass it.
"""
import argparse
import csv
import json
from multiprocessing import Pool

import numpy as np

from .config import create_run, load_config, write_json
from .simulation import COLUMNS, run_simulation

DEFAULT_CONFIG = 'Config/measured_config_motor.json'

# Controller variants: overrides applied on top of the measured config.
VARIANTS = {
    # as designed (deck / Phase E): fixed assumed target speed + integral, EKF process noise 0.012
    'bearing_only': {'controller': 'bearing_only'},
    'lqi': {'controller': 'lqi'},
    'place': {'controller': 'place'},
    # tuned on seeds 3000-3011 (2 Dec 2026): smoother target-velocity model in the EKF. The measured
    # target is a constant-speed rover; its speed estimate errs by ~0.02 m/s rms while the EKF claimed 0.16.
    'lqi_tuned': {'controller': 'lqi', 'process_acceleration_noise': .004},
    # professor's suggestion: LOS / pursuit feedforward of the EKF target velocity (speed + LOS rate),
    # low-passed (tau 3 s) so pair-to-pair estimate noise does not reach the motors; same tuned EKF.
    'lqi_pursuit_ff': {'controller': 'lqi', 'process_acceleration_noise': .004, 'pursuit_feedforward': True,
                       'feedforward_tau_s': 3.},
}
COLORS = {'bearing_only': '#707070', 'lqi': '#2364aa', 'place': '#dc7c27', 'lqi_tuned': '#2a9d5c',
          'lqi_pursuit_ff': '#8c4e9f'}


def scenarios(vt):
    """Scenario specs for target speed vt (m/s). 'v_max' is the largest target speed the scenario uses."""
    return {
        'nominal': dict(spec={}, v_max=vt, speed_scale=1.),
        'speed_unknown_slow': dict(spec={'target_speed': .7*vt}, v_max=.7*vt, speed_scale=1.),
        'speed_unknown_fast': dict(spec={'target_speed': 1.3*vt}, v_max=1.3*vt, speed_scale=1.),
        'speed_step_up': dict(spec={'speed_step': .5*vt}, v_max=1.5*vt, speed_scale=1.),
        'stop_and_go': dict(spec={'profile': [[0, vt, 0], [20, 0., 0], [27, vt, 0]]}, v_max=vt, speed_scale=1.),
        'turn': dict(spec={'target_yaw': .05}, v_max=vt, speed_scale=1.),
        'outage_5s': dict(spec={'outage': [18., 23.]}, v_max=vt, speed_scale=1.),
        'noise_drops_reflections': dict(spec={'noise_scale': 2., 'drop': .15, 'reflection': .12, 'jitter': .15},
                                        v_max=vt, speed_scale=1.),
        'actuator_mismatch': dict(spec={'speed_scale': .8, 'lag_scale': 1.7}, v_max=vt, speed_scale=.8),
        'gain_bias_20pct': dict(spec={'gain_scale': 1.2}, v_max=vt, speed_scale=1.),
        'room_multipath_s1': dict(spec={'fringe_ln_sd': .144, 'room_bearing_sd_deg': 23.}, v_max=vt, speed_scale=1.),
    }


def feasible(sc, cfg):
    return sc['v_max'] <= .95*cfg['max_speed']*sc['speed_scale']


def _one(job):
    cfg, variant, scen, spec, seed, record = job
    m, rows = run_simulation(cfg, spec, seed, record=record)
    return variant, scen, seed, m, rows


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--config', default=DEFAULT_CONFIG)
    p.add_argument('--target-speed', type=float, default=.10, help='target speed vt in m/s (PWM 45 = 0.100 m/s)')
    p.add_argument('--seeds', type=int, default=24)
    p.add_argument('--seed-start', type=int, default=5000, help='5000+ = held out (tuning used 3000-3011)')
    p.add_argument('--variants', nargs='+', default=list(VARIANTS), choices=list(VARIANTS))
    p.add_argument('--scenarios', nargs='+', help='subset of scenario names')
    p.add_argument('--set', nargs='*', default=[], metavar='KEY=JSON', help='extra config overrides, e.g. coast_s=2')
    p.add_argument('--workers', type=int, default=2)
    a = p.parse_args()

    base = load_config(a.config)
    base = dict(base, nominal_speed=a.target_speed)
    for kv in a.set:
        k, v = kv.split('=', 1); base[k] = json.loads(v)
    scs = scenarios(a.target_speed)
    if a.scenarios:
        scs = {k: scs[k] for k in a.scenarios}
    seeds = list(range(a.seed_start, a.seed_start+a.seeds))
    out = create_run('study', dict(base, study={'config': a.config, 'target_speed': a.target_speed, 'seeds': seeds,
                                               'variants': {v: VARIANTS[v] for v in a.variants},
                                               'scenarios': {k: v['spec'] for k, v in scs.items()}}))
    jobs = [(dict(base, **VARIANTS[v]), v, s, scs[s]['spec'], seed, seed == seeds[0])
            for v in a.variants for s in scs for seed in seeds]
    with Pool(a.workers) as pool:
        results = pool.map(_one, jobs, chunksize=4)

    keys = ['steady_range_error_m', 'tail_range_rmse_m', 'iae_range_m_s', 'tail_bearing_rms_deg', 'tracking_fraction',
            'minimum_range_m', 'safe_clearance', 'practical_tracking_pass']
    traces = {}
    with (out/'individual.csv').open('w', newline='') as f:
        w = csv.writer(f); w.writerow(['variant', 'scenario', 'seed', *keys])
        for v, s, seed, m, rows in results:
            w.writerow([v, s, seed, *[m[k] for k in keys]])
            if rows is not None:
                traces[(v, s)] = rows
    summary = []
    for s, sc in scs.items():
        for v in a.variants:
            ms = [m for vv, ss, _, m, _ in results if vv == v and ss == s]
            summary.append({'scenario': s, 'variant': v, 'feasible': feasible(sc, base), 'n': len(ms),
                            'passes': sum(m['practical_tracking_pass'] for m in ms),
                            'median_tail_rmse_m': float(np.median([m['tail_range_rmse_m'] for m in ms])),
                            'median_iae_m_s': float(np.median([m['iae_range_m_s'] for m in ms])),
                            'mean_tail_error_m': float(np.mean([m['steady_range_error_m'] for m in ms])),
                            'worst_bearing_rms_deg': float(np.max([m['tail_bearing_rms_deg'] for m in ms])),
                            'mean_tracking_fraction': float(np.mean([m['tracking_fraction'] for m in ms])),
                            'clearance_violations': sum(not m['safe_clearance'] for m in ms),
                            'min_range_m': float(np.min([m['minimum_range_m'] for m in ms]))})
    with (out/'summary.csv').open('w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(summary[0])); w.writeheader(); w.writerows(summary)
    write_json(out/'summary.json', summary)
    plots(out, base, scs, a.variants, summary, results, traces, seeds[0])
    print_table(summary, scs, a.variants, len(seeds), a.target_speed)
    print(out)


def print_table(summary, scs, variants, n, vt):
    print(f'\nTarget {vt} m/s, measured parameters. Cells: passes/{n}, median tail range RMSE (m). * = infeasible')
    print('scenario'.ljust(26)+''.join(v[:13].rjust(15) for v in variants))
    tot = {v: 0 for v in variants}; totf = {v: 0 for v in variants}
    for s in scs:
        line = s[:25].ljust(26)
        for v in variants:
            r = next(r for r in summary if r['scenario'] == s and r['variant'] == v)
            tot[v] += r['passes']; totf[v] += r['passes'] if r['feasible'] else 0
            line += f"{r['passes']:2d} {r['median_tail_rmse_m']:5.2f}{'' if r['feasible'] else '*'}".rjust(15)
        print(line)
    print('median IAE (m s)'.ljust(26)+''.join(f"{np.median([r['median_iae_m_s'] for r in summary if r['variant'] == v and r['feasible']]):.2f}".rjust(15) for v in variants))
    print('TOTAL (feasible only)'.ljust(26)+''.join(f'{totf[v]}'.rjust(15) for v in variants))
    print('clearance violations:', sum(r['clearance_violations'] for r in summary))


def plots(out, cfg, scs, variants, summary, results, traces, seed):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    plt.rcParams.update({'font.size': 10, 'axes.spines.top': False, 'axes.spines.right': False, 'figure.dpi': 140})
    names = list(scs)
    # 1. pass-rate matrix
    M = np.array([[next(r for r in summary if r['scenario'] == s and r['variant'] == v)['passes'] /
                   max(1, next(r for r in summary if r['scenario'] == s and r['variant'] == v)['n'])
                   for v in variants] for s in names])
    fig, ax = plt.subplots(figsize=(1.6*len(variants)+3, .45*len(names)+1.6), layout='constrained')
    im = ax.imshow(M, cmap='Blues', vmin=0, vmax=1, aspect='auto')
    for i, s in enumerate(names):
        for j, v in enumerate(variants):
            ax.text(j, i, f'{M[i, j]:.0%}', ha='center', va='center', color='white' if M[i, j] > .6 else 'black', fontsize=9)
        if not feasible(scs[s], cfg):
            ax.add_patch(plt.Rectangle((-.5, i-.5), len(variants), 1, fill=False, hatch='///', ec='#b33232', lw=0))
    ax.set_xticks(range(len(variants)), variants, rotation=20, ha='right')
    ax.set_yticks(range(len(names)), [n.replace('_', ' ') + ('' if feasible(scs[n], cfg) else '  (infeasible)') for n in names])
    ax.set_title(f'Practical tracking pass rate | measured parameters, target {cfg["nominal_speed"]:.2f} m/s')
    fig.colorbar(im, ax=ax, shrink=.7, label='pass rate'); fig.savefig(out/'fig_pass_matrix.png'); plt.close(fig)
    # 2. RMSE distributions
    fig, ax = plt.subplots(figsize=(max(9, 1.1*len(names)), 4.5), layout='constrained')
    w = .8/len(variants)
    for j, v in enumerate(variants):
        data = [[m['tail_range_rmse_m'] for vv, ss, _, m, _ in results if vv == v and ss == s] for s in names]
        bp = ax.boxplot(data, positions=np.arange(len(names))+(j-(len(variants)-1)/2)*w, widths=w*.9,
                        patch_artist=True, showfliers=True, manage_ticks=False)
        for b in bp['boxes']:
            b.set(facecolor=COLORS.get(v, '#999'), alpha=.75)
        ax.plot([], [], 's', color=COLORS.get(v, '#999'), label=v)
    ax.axhline(.15, ls='--', color='black', lw=.8, label='0.15 m')
    ax.set_yscale('log'); ax.set_ylabel('tail range RMSE (m), last 10 s')
    ax.set_xticks(range(len(names)), [n.replace('_', '\n') for n in names], fontsize=8)
    ax.legend(ncol=len(variants)+1, fontsize=8, loc='upper left'); ax.grid(alpha=.2, axis='y')
    fig.savefig(out/'fig_rmse.png'); plt.close(fig)
    # 3. traces and paths per scenario (first seed)
    mode_y = {'TRACK': 3, 'HOLD': 2, 'ACQUIRE': 1, 'STOP': 0}
    for s in names:
        fig, axes = plt.subplots(4, 1, figsize=(10, 9), sharex=True, layout='constrained',
                                 gridspec_kw={'height_ratios': [3, 2, 2, 1]})
        for v in variants:
            rows = traces.get((v, s))
            if rows is None:
                continue
            a = np.array([r[:13] for r in rows], float); c = COLORS.get(v, '#999')
            axes[0].plot(a[:, 0], a[:, 1], color=c, label=v)
            axes[0].plot(a[:, 0], a[:, 3], color=c, lw=.6, ls=':', alpha=.8)
            axes[1].plot(a[:, 0], np.rad2deg(a[:, 2]), color=c)
            axes[2].plot(a[:, 0], a[:, 7], color=c)
            axes[3].plot(a[:, 0], [mode_y.get(r[13], -1) for r in rows], color=c, drawstyle='steps-post')
        axes[0].axhline(cfg['desired_range'], ls='--', color='black', lw=.8, label='d*')
        axes[0].axhline(cfg['clearance'], ls=':', color='#b33232', lw=.8, label='clearance')
        axes[0].set_ylabel('range (m)\nsolid true, dotted est.'); axes[0].legend(ncol=4, fontsize=8)
        axes[1].set_ylabel('true bearing (deg)'); axes[2].set_ylabel('speed cmd (m/s)')
        axes[2].axhline(cfg['max_speed'], ls=':', color='black', lw=.8)
        axes[3].set_yticks(list(mode_y.values()), list(mode_y)); axes[3].set_xlabel('time (s)')
        for ax in axes:
            ax.grid(alpha=.2)
        fig.suptitle(f'{s.replace("_", " ")} | measured parameters, target {cfg["nominal_speed"]:.2f} m/s, seed {seed}')
        fig.savefig(out/f'trace_{s}.png'); plt.close(fig)
        fig, ax = plt.subplots(figsize=(8, 5), layout='constrained')
        first = True
        for v in variants:
            rows = traces.get((v, s))
            if rows is None:
                continue
            a = np.array([r[:13] for r in rows], float)
            if first:
                ax.plot(a[:, 11], a[:, 12], color='black', lw=2, label='target'); first = False
            ax.plot(a[:, 9], a[:, 10], color=COLORS.get(v, '#999'), label=v)
        ax.set_aspect('equal', adjustable='datalim'); ax.grid(alpha=.2); ax.legend(fontsize=8)
        ax.set(xlabel='x (m)', ylabel='y (m)', title=f'Paths: {s.replace("_", " ")}, seed {seed}')
        fig.savefig(out/f'paths_{s}.png'); plt.close(fig)


if __name__ == '__main__':
    main()
