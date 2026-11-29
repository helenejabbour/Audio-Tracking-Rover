"""Fit the direct + diffuse range law to captures at known ranges.

Model, per pair (geometric-mean power of the two horn sides, as the live estimator uses it):

    A- A+ = K^2 x + R^2,   x = exp(-(e^2 + delta^2)/sigma^2) / rho^(2n)

K is the direct-field constant (on-axis amplitude at 1 m), R the diffuse (reverberant) amplitude,
which reaches the horn equally from all sides, and e the horn-relative bearing the estimator uses.
By default e is the per-pair estimate from the config's bin_model, so that the fitted law makes the
estimator itself unbiased on these captures; --true-angle uses beta_true - phi_c instead.

The per-capture medians are fitted by relative least squares (weights 1/(A- A+)^2). The critical
distance r_c = K exp(-delta^2/(2 sigma^2)) / R is where direct and diffuse power are equal at e = 0;
n_eff = direct/total power is the local decay exponent. Prints the fit and the residual of each
capture; --out writes a config with amplitude_constant, diffuse_amplitude and range_exponent = 1.

    python3 Tools/fit_range_law.py --config /home/pi/rover1_trial.json Runs/.../*_capture [--out new.json]
"""
import argparse
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from rover.bearing_cal import load_capture            # noqa: E402
from rover.config import load_config                  # noqa: E402
from rover.sensing import combine_bins, per_tone_bearing, quality_ok   # noqa: E402


def capture_point(path, cfg, true_angle=False):
    """Median (A- A+, x, rho, e_true) of one capture's valid pairs."""
    rows = [r for r in load_capture(path) if quality_ok(r['flags']) and '_bins' in r]
    if not rows:
        raise ValueError(f'{path}: no valid multi-tone pairs')
    model, weights = cfg.get('bin_model'), cfg.get('bin_weights')
    if model is None and not true_angle:
        raise ValueError('the config has no bin_model: use --true-angle')
    sigma, n = np.deg2rad(cfg['sigma_deg']), cfg['range_exponent']
    rho = float(rows[0]['rho_true']); e_true = float(rows[0]['beta_true'])-float(rows[0]['phi_c'])
    total, x = [], []
    for r in rows:
        bm, bp, nm, np_, _ = r['_bins']
        total.append(combine_bins(bm, nm, weights)*combine_bins(bp, np_, weights))
        e = np.deg2rad(e_true if true_angle else per_tone_bearing(bm, bp, nm, np_, model))
        delta = np.deg2rad(float(r['dlt']))
        x.append(np.exp(-(e*e+delta*delta)/sigma**2)/rho**(2*n))
    return dict(path=str(path), rho=rho, e_true=e_true, total=float(np.median(total)), x=float(np.median(x)),
                pairs=len(rows), delta=float(np.median([float(r['dlt']) for r in rows])))


def fit_power(points):
    """Two-point (or more) power law ln sqrt(A- A+) = ln K - n ln rho + ln sqrt(x rho^2n): least squares in
    the log domain. It is monotonic at every range (no diffuse_dominated rejections beyond r_c), and exact
    at two calibration ranges, so it is the robust choice for a start beyond the critical distance."""
    y = np.array([.5*np.log(p['total'])-.5*np.log(p['x']*p['rho']**2) for p in points])   # = ln K - n ln rho
    A = np.array([[1., -np.log(p['rho'])] for p in points])
    lnK, n = np.linalg.lstsq(A, y, rcond=None)[0]
    return float(np.exp(lnK)), float(n)


def fit(points):
    """Relative least squares for (K^2, R^2) >= 0; R = 0 if the data show no diffuse floor."""
    A = np.array([[p['x'], 1.] for p in points]); y = np.array([p['total'] for p in points]); w = 1/y
    sol = np.linalg.lstsq(A*w[:, None], y*w, rcond=None)[0]
    if sol[1] < 0 or len({round(p['rho'], 3) for p in points}) < 2:
        sol = np.array([np.sum(w*w*y*A[:, 0])/np.sum(w*w*A[:, 0]**2), 0.])
    return float(np.sqrt(sol[0])), float(np.sqrt(max(sol[1], 0.)))


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('captures', nargs='+'); p.add_argument('--config', required=True)
    p.add_argument('--true-angle', action='store_true', help='use beta_true - phi_c instead of the estimated bearing')
    p.add_argument('--max-angle', type=float, default=25., help='use captures with |beta_true - phi_c| <= this (deg)')
    p.add_argument('--power-law', action='store_true',
                   help='also fit K and the exponent n (no diffuse term) and write that law with --out')
    p.add_argument('--out', help='write a copy of --config with the fitted law')
    a = p.parse_args(argv)
    cfg = dict(load_config(a.config), range_exponent=1.)      # x is built with n = 1; the power fit finds n
    points = [q for q in (capture_point(c, cfg, a.true_angle) for c in a.captures) if abs(q['e_true']) <= a.max_angle]
    if len(points) < 2:
        p.error('need at least two captures within --max-angle')
    if a.power_law:
        Kp, n = fit_power(points)
        print(f'power law: K = {Kp:.2f}, n = {n:.3f}')
        for q in points:
            rho_hat = (Kp*np.sqrt(q['x']*q['rho']**2/q['total']))**(1/n)
            print(f"  {Path(q['path']).name:58s} rho {q['rho']:.2f}  rho_hat {rho_hat:.3f}  ln err {np.log(rho_hat/q['rho']):+.3f}")
        if a.out:
            raw = json.loads(Path(a.config).read_text(encoding='utf-8'))
            raw.update(amplitude_constant=Kp, range_exponent=n, diffuse_amplitude=0.)
            raw['range_law_fit'] = {'model': 'sqrt(A-A+) = K exp(-(e^2+delta^2)/(2 sigma^2)) rho^-n', 'K': Kp, 'n': n,
                                    'captures': [q['path'] for q in points], 'true_angle': a.true_angle}
            Path(a.out).write_text(json.dumps(raw, indent=2)+'\n', encoding='utf-8')
            load_config(a.out)
            print(f'wrote {a.out}')
            a.out = None
    K, R = fit(points)
    delta = np.deg2rad(np.median([q['delta'] for q in points])); sigma = np.deg2rad(cfg['sigma_deg'])
    r_c = K*np.exp(-delta*delta/(2*sigma*sigma))/R if R > 0 else np.inf
    print(f'K = {K:.2f} (direct, 1 m on axis), R = {R:.2f} (diffuse), critical distance r_c = {r_c:.2f} m')
    print(f"{'capture':58s} {'rho':>5s} {'e_true':>6s} {'pairs':>5s} {'n_eff':>5s} {'rho_hat':>7s} {'ln err':>7s}")
    for q in points:
        direct = q['total']-R*R
        rho_hat = q['rho']*(K*K*q['x']/direct)**(1/(2*cfg['range_exponent'])) if direct > 0 else np.inf
        print(f"{Path(q['path']).name:58s} {q['rho']:5.2f} {q['e_true']:+6.1f} {q['pairs']:5d} {direct/q['total']:5.2f} "
              f"{rho_hat:7.3f} {np.log(rho_hat/q['rho']):+7.3f}")
    if a.out:
        raw = json.loads(Path(a.config).read_text(encoding='utf-8'))
        raw.update(amplitude_constant=K, diffuse_amplitude=R, range_exponent=1.0)
        raw['range_law_fit'] = {'model': 'A-A+ = K^2 exp(-(e^2+delta^2)/sigma^2)/rho^2 + R^2', 'K': K, 'R': R,
                                'critical_distance_m': None if not np.isfinite(r_c) else float(r_c),
                                'captures': [q['path'] for q in points], 'true_angle': a.true_angle}
        Path(a.out).write_text(json.dumps(raw, indent=2)+'\n', encoding='utf-8')
        load_config(a.out)
        print(f'wrote {a.out}')


if __name__ == '__main__':
    main()
