"""Regenerate every simulation/test result claimed in the report and deck, then check each claim.

From the repository root:

    python repro/run_all.py                 # everything (~4-6 min on a laptop, 2 cores)
    python repro/run_all.py --only tests val_sim replay      # a subset of steps
    python repro/run_all.py --check-only    # re-check the runs recorded in repro/out/runs.json

Steps (each writes a normal timestamped folder under Runs/<today>/):
    tests     python -m unittest discover -s Tests
    val_sim   python -m rover.validate    --config Config/simulation.json      --seeds 12 --seed-start 3000   (report §VIII)
    val_meas  python -m rover.validate    --config Config/measured_sensor.json --seeds 12 --seed-start 3000   (20 Nov reference run)
    val_motor python -m rover.validate    --config Config/measured_config_motor.json --seeds 12 --seed-start 3000
              (full following suite on the MEASURED sensor + vehicle parameters; not in the report or deck)
    Try another target speed:  python repro/variant.py nominal_speed=0.10  (writes a config, then run rover.validate on it)
    sens      python -m rover.sensitivity --config Config/simulation.json      --seeds 6  --seed-start 4000   (report §VIII-D)
    replay    python -m rover.live --config Config/simulation.json --replay <legacy static log>               (report §IX-A)
    phase_e   python -m rover.phase_e     --config Config/measured_config_motor.json --seeds 16               (deck slides 10-11, 24)
    t1        python Tools/t1_approach_sim.py  (48 seeds)  +  repro/t1_metrics.py                              (deck slide 19)
    hw        recompute hardware statistics from Runs/2026-11-29/tier1_log.csv, tier1b_log.csv               (deck slides 22, 24)

Outputs: repro/out/LEDGER.md (claim-by-claim table), repro/out/ledger.csv, repro/out/runs.json.
"""
import argparse
import csv
import json
import re
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
import pandas as pd

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
OUT = HERE / 'out'
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(HERE))

PY = sys.executable
LEGACY_LOG = 'Data/raw/2026-10-22_E0_baseline/E0_static_20261022_134646.csv'
STEPS = {
    'tests': [PY, '-m', 'unittest', 'discover', '-s', 'Tests'],
    'val_sim': [PY, '-m', 'rover.validate', '--config', 'Config/simulation.json', '--seeds', '12', '--seed-start', '3000', '--skip-tests'],
    'val_meas': [PY, '-m', 'rover.validate', '--config', 'Config/measured_sensor.json', '--seeds', '12', '--seed-start', '3000', '--skip-tests'],
    'val_motor': [PY, '-m', 'rover.validate', '--config', 'Config/measured_config_motor.json', '--seeds', '12', '--seed-start', '3000', '--skip-tests'],
    'sens': [PY, '-m', 'rover.sensitivity', '--config', 'Config/simulation.json', '--seeds', '6', '--seed-start', '4000'],
    'replay': [PY, '-m', 'rover.live', '--config', 'Config/simulation.json', '--replay', LEGACY_LOG],
    'phase_e': [PY, '-m', 'rover.phase_e', '--config', 'Config/measured_config_motor.json', '--seeds', '16'],
    't1': [PY, 'Tools/t1_approach_sim.py'],
    'hw': None,
}


def run_dirs():
    return {p for p in (ROOT / 'Runs').glob('*/*') if p.is_dir()}


def run_step(name, log):
    cmd = STEPS[name]
    if cmd is None:
        return {'cmd': None, 'run': None, 'seconds': 0.0, 'returncode': 0}
    before = run_dirs()
    t0 = time.time()
    print(f'[{name}] {" ".join(cmd[1:])}', flush=True)
    p = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True)
    (OUT / f'{name}.log').write_text(p.stdout + '\n--- stderr ---\n' + p.stderr)
    new = sorted(run_dirs() - before, key=lambda d: d.name)
    rec = {'cmd': ' '.join(cmd[1:]), 'run': str(new[-1].relative_to(ROOT)) if new else None,
           'seconds': round(time.time() - t0, 1), 'returncode': p.returncode}
    if name == 'tests':
        m = re.search(r'Ran (\d+) tests', p.stderr)
        rec['ran'] = int(m.group(1)) if m else None
        rec['ok'] = p.returncode == 0 and bool(re.search(r'^OK', p.stderr, re.M))
    if name == 't1' and new:
        from t1_metrics import one_level
        meta = json.loads((new[-1] / 'meta.json').read_text())
        T = pd.read_csv(new[-1] / 'traces.csv', usecols=['law', 'level', 'seed', 't', 'rho', 'beta', 'omega', 'mode', 'reason'])
        for lev in meta['levels']:
            one_level(T[T.level == lev], meta).to_csv(new[-1] / f"t1_metrics_{lev.replace(' ', '_')}_py.csv", index=False)
    status = 'ok' if p.returncode == 0 else f'FAILED (exit {p.returncode}, see repro/out/{name}.log)'
    print(f'[{name}] {status} in {rec["seconds"]} s -> {rec["run"]}', flush=True)
    return rec


def hardware_stats():
    t1 = pd.read_csv(ROOT / 'Runs/2026-11-29/tier1_log.csv')
    t1b = pd.read_csv(ROOT / 'Runs/2026-11-29/tier1b_log.csv')
    lqr, bo = t1[t1.controller == 'lqi'], t1[t1.controller == 'bearing_only']
    return {
        't1_lqr_k': int((lqr.success == 'yes').sum()), 't1_lqr_n': len(lqr),
        't1_bo_k': int((bo.success == 'yes').sum()), 't1_bo_n': len(bo),
        't1_lqr_tstop': float(lqr.time_to_stop_s.mean()), 't1_all_tstop': float(t1.time_to_stop_s.mean()),
        't1_ctrl_sd': float((t1.rho_hat_at_stop_m - 1.0).std(ddof=1)),
        't1_sens_sd': float((t1.final_range_m - t1.rho_hat_at_stop_m).std(ddof=1)),
        't1b_k': int((t1b.success_10cm == 'yes').sum()),
        't1b_mean': float((t1b.final_range_m - 1.0).mean()), 't1b_sd': float(t1b.final_range_m.std(ddof=1)),
    }


def load(runs):
    R = {}
    rp = lambda k: ROOT / runs[k]['run']
    if runs.get('tests'):
        R['tests'] = runs['tests']
    for k in ('val_sim', 'val_meas'):
        if runs.get(k, {}).get('run'):
            ind = json.loads((rp(k) / 'individual_metrics.json').read_text())
            R[k] = {'aggregate': json.loads((rp(k) / 'aggregate_metrics.json').read_text()),
                    'individual': ind, 'n_trials': len(ind)}
    if runs.get('sens', {}).get('run'):
        with open(rp('sens') / 'summary.csv') as f:
            R['sensitivity'] = list(csv.DictReader(f))
        R['sensitivity_n'] = len(json.loads((rp('sens') / 'individual_metrics.json').read_text()))
    if runs.get('replay', {}).get('run'):
        R['replay'] = json.loads((rp('replay') / 'summary.json').read_text())
    if runs.get('phase_e', {}).get('run'):
        R['phase_e'] = json.loads((rp('phase_e') / 'analysis.json').read_text())
    if runs.get('t1', {}).get('run'):
        R['t1'] = {lev: pd.read_csv(rp('t1') / f't1_metrics_{lev.replace(" ", "_")}_py.csv') for lev in ('none', 's1 measured')}
    from rover import config, model
    d = model.design(config.load_config(str(ROOT / 'Config/simulation.json')), 'lqi')
    R['gain_sim'] = d['K'].tolist()
    R['poles_sim'] = sorted(np.abs(np.linalg.eigvals(d['Ad'] - d['Bd'] @ d['K'])).tolist())
    R['hw'] = hardware_stats()
    return R


def fmt(v):
    if isinstance(v, (bool, np.bool_)):
        return str(int(v))
    if isinstance(v, (int, np.integer)):
        return str(int(v))
    if isinstance(v, (float, np.floating)):
        return f'{v:.6g}'
    return str(v)


def check(R, runs):
    from claims import CLAIMS, UNTRACEABLE
    rows = []
    for c in CLAIMS:
        try:
            got = c['get'](R)
            ok = (got == c['exp']) if c['tol'] is None else abs(float(got) - c['exp']) <= c['tol']
            status = 'MATCH' if ok else ('DIFFERS (see note)' if c.get('note') else 'MISMATCH')
        except Exception as e:  # noqa: BLE001 - a missing step should not hide the other claims
            got, status = f'n/a ({type(e).__name__}: {e})', 'NOT RUN'
        rows.append({'id': c['id'], 'source': c['src'], 'claim': c['what'], 'claimed': fmt(c['exp']),
                     'tolerance': '' if c['tol'] is None else fmt(c['tol']), 'reproduced': fmt(got),
                     'status': status, 'note': c.get('note', '')})
    OUT.mkdir(exist_ok=True)
    with open(OUT / 'ledger.csv', 'w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader(); w.writerows(rows)
    counts = {s: sum(r['status'] == s for r in rows) for s in ('MATCH', 'DIFFERS (see note)', 'MISMATCH', 'NOT RUN')}
    md = ['# Reproduction ledger', '',
          f'Generated {time.strftime("%Y-%m-%d %H:%M")} with Python {sys.version.split()[0]}, numpy {np.__version__}. '
          f'Repository commit: `{git_head()}`.', '',
          ' | '.join(f'**{k}** {v}' for k, v in counts.items()), '',
          '## Runs used', '', '| Step | Command | Run folder | Time (s) |', '|---|---|---|---:|']
    md += [f'| {k} | `{v.get("cmd") or "(recomputed from logs)"}` | `{v.get("run") or "-"}` | {v.get("seconds", "")} |' for k, v in runs.items()]
    md += ['', '## Claims', '', '| ID | Source | Claim | Claimed | Reproduced | Status | Note |', '|---|---|---|---:|---:|---|---|']
    md += [f'| {r["id"]} | {r["source"]} | {r["claim"]} | {r["claimed"]}{" ± " + r["tolerance"] if r["tolerance"] else ""} | '
           f'{r["reproduced"]} | {r["status"]} | {r["note"]} |' for r in rows]
    md += ['', '## Claims no committed script or log produces', '', '| Source | Claim | What the repository has instead |', '|---|---|---|']
    md += [f'| {a} | {b} | {c} |' for a, b, c in UNTRACEABLE]
    (OUT / 'LEDGER.md').write_text('\n'.join(md) + '\n', encoding='utf-8')
    print('\n' + ' | '.join(f'{k} {v}' for k, v in counts.items()))
    for r in rows:
        if r['status'] != 'MATCH':
            print(f'  {r["id"]:4s} {r["status"]:18s} claimed {r["claimed"]:>10s}  got {r["reproduced"]:>10s}  {r["claim"]}')
    print(f'\nLedger: {OUT / "LEDGER.md"}')
    return counts


def git_head():
    try:
        return subprocess.run(['git', 'rev-parse', '--short', 'HEAD'], cwd=ROOT, capture_output=True, text=True).stdout.strip() or 'unknown'
    except OSError:
        return 'unknown'


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--only', nargs='+', choices=list(STEPS), help='run only these steps (others reuse repro/out/runs.json)')
    ap.add_argument('--check-only', action='store_true', help='do not run anything; re-check recorded runs')
    a = ap.parse_args()
    OUT.mkdir(exist_ok=True)
    rec_path = OUT / 'runs.json'
    runs = json.loads(rec_path.read_text()) if rec_path.exists() else {}
    if not a.check_only:
        for name in (a.only or list(STEPS)):
            runs[name] = run_step(name, OUT)
            rec_path.write_text(json.dumps(runs, indent=1))
    counts = check(load(runs), runs)
    sys.exit(1 if counts['MISMATCH'] else 0)


if __name__ == '__main__':
    main()
