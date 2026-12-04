"""Python port of the metrics block of Matlab/t1_approach_comparison.m (no MATLAB needed).

Reads <run>/traces.csv + meta.json written by Tools/t1_approach_sim.py and writes
<run>/t1_metrics_<level>_py.csv with the same columns as the MATLAB t1_metrics_<level>.csv.

    python repro/t1_metrics.py [RUN_DIR]          # default: newest Runs/*/*_t1_approach_sim
"""
import json
import sys
from pathlib import Path

import numpy as np
import pandas as pd

ROOT = Path(__file__).resolve().parents[1]
LAWS = ['open_loop', 'place', 'lqi']
NAMES = ['open loop (timed drive)', 'pole placement', 'scheduled LQR']
STOP_REASON = ['timed_drive_end', 'stationary_target_standoff', 'stationary_target_standoff']
START_MODE = ['OPEN', 'TRACK', 'TRACK']


def one_level(L, meta):
    rs, tol, clr = meta['standoff_m'], meta['tolerance_m'], meta['clearance_m']
    rows = []
    for k, law in enumerate(LAWS):
        X = L[L.law == law].sort_values(['seed', 't'])
        rf, bf, tstop, ts, eff, ok, rmin = [], [], [], [], [], [], []
        for _, g in X.groupby('seed', sort=True):
            t = g.t.to_numpy(); rho = g.rho.to_numpy(); beta = g.beta.to_numpy()
            om = g.omega.to_numpy(); reason = g.reason.to_numpy(); mode = g['mode'].to_numpy()
            dt = t[1] - t[0]
            hit = np.flatnonzero(reason == STOP_REASON[k]); i = hit[0] if hit.size else len(t) - 1
            latched = reason[-1] == STOP_REASON[k]
            j0 = np.flatnonzero(mode == START_MODE[k]); i0 = j0[0] if j0.size else 0
            rf.append(rho[i]); bf.append(abs(np.degrees(beta[i]))); tstop.append(t[i])
            ok.append(latched and abs(rho[i] - rs) <= tol and rho.min() >= clr)
            seg = np.abs(np.degrees(beta[i0:i + 1])) > 5
            bad = np.flatnonzero(seg)
            if bad.size == 0:
                ts.append(t[i0])
            elif bad[-1] < len(seg) - 1:
                ts.append(t[i0 + bad[-1] + 1])
            else:
                ts.append(np.nan)
            eff.append(np.sum(om[:i + 1] ** 2) * dt)
            rmin.append(rho.min())
        rf = np.array(rf); tstop = np.array(tstop)
        if k == 0:
            ts = [np.nan] * len(ts)
        rows.append(dict(
            law=NAMES[k], n=len(rf), successes=int(np.sum(ok)), success_pct=100 * np.mean(ok),
            stop_time_s=tstop.mean(), stop_time_sd=tstop.std(ddof=1),
            final_range_err_m=np.mean(rf - rs), final_range_err_sd=np.std(rf - rs, ddof=1),
            final_abs_bearing_deg=np.mean(bf),
            bearing_settle_5deg_s=np.nanmean(ts) if not np.all(np.isnan(ts)) else np.nan,
            effort_int_omega2=np.mean(eff), min_range_m=np.min(rmin)))
    return pd.DataFrame(rows)


def main():
    if len(sys.argv) > 1:
        run = Path(sys.argv[1])
    else:
        runs = sorted(ROOT.glob('Runs/*/*_t1_approach_sim'), key=lambda p: p.name)
        if not runs:
            sys.exit('No *_t1_approach_sim run: python Tools/t1_approach_sim.py')
        run = runs[-1]
    meta = json.loads((run / 'meta.json').read_text())
    T = pd.read_csv(run / 'traces.csv', usecols=['law', 'level', 'seed', 't', 'rho', 'beta', 'omega', 'mode', 'reason'])
    for lev in meta['levels']:
        M = one_level(T[T.level == lev], meta)
        out = run / f"t1_metrics_{lev.replace(' ', '_')}_py.csv"
        M.to_csv(out, index=False)
        print(f'\n{run.name}  level "{lev}"\n{M.to_string(index=False)}\n-> {out}')


if __name__ == '__main__':
    main()
