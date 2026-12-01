"""Group the bearing-recalibration captures (29 Nov evening) into the protocol's sets.

    python3 Tools/bcal_sets.py CAPTURE...               # table, missing poses, quality flags
    python3 Tools/bcal_sets.py --set fit CAPTURE...     # one folder per line, for $(...) substitution

Sets (bearing recalibration protocol, 29 Nov):
  fold      captures with |beta - phi_c| > --max-e (default 40 deg): shows where the amplitude ratio folds
  validate  1.0 m captures with |beta| = 20 deg inside that span, held out of the fit: the Tier 1b gate
            (body-yaw interpolation between the fitted 0 and +-40 deg)
  fit       every other capture
  range     beta = 0 captures at every range, for Tools/fit_range_law.py
"""
import argparse
import csv
import sys
from pathlib import Path

PLAN = [(1.0, b, p) for b in (0, 20, 40, -20, -40) for p in (-30, 0, 20)] + \
       [(1.5, 0, p) for p in (-30, 0, 20)] + [(1.75, 0, 0)]


def info(path):
    rows = list(csv.DictReader((Path(path)/'samples.csv').open(newline='')))
    if not rows:
        return None
    r0 = rows[0]
    rho, beta, phi = float(r0['rho_true']), float(r0['beta_true']), float(r0['phi_c'])
    return dict(path=str(path), rho=rho, beta=beta, phi=phi, e=beta-phi, pairs=len(rows),
                valid=sum(r['valid'] == '1' for r in rows), label=r0['label'])


def group(c, max_e):
    if abs(c['e']) > max_e:
        return 'fold'
    if abs(c['rho']-1.0) < .05 and abs(abs(c['beta'])-20) < .5:
        return 'validate'
    return 'fit'


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('captures', nargs='+'); p.add_argument('--set', choices=['fit', 'validate', 'fold', 'range'])
    p.add_argument('--max-e', type=float, default=40.)
    a = p.parse_args(argv)
    caps = [c for c in (info(x) for x in a.captures) if c is not None]
    if a.set:
        pick = [c for c in caps if (abs(c['beta']) < .5 if a.set == 'range' else group(c, a.max_e) == a.set)]
        print('\n'.join(c['path'] for c in pick))
        return
    print(f"{'capture':34s} {'rho':>5s} {'beta':>5s} {'phi':>5s} {'e':>5s} {'valid':>9s}  set")
    for c in sorted(caps, key=lambda c: (c['rho'], c['beta'], c['phi'])):
        flag = '  <- redo: fewer than 30 valid pairs' if c['valid'] < 30 else ''
        print(f"{Path(c['path']).name:34s} {c['rho']:5.2f} {c['beta']:+5.0f} {c['phi']:+5.0f} {c['e']:+5.0f} "
              f"{c['valid']:4d}/{c['pairs']:<4d}  {group(c, a.max_e)}{flag}")
    have = {(round(c['rho'], 2), round(c['beta']), round(c['phi'])) for c in caps}
    missing = [q for q in PLAN if (round(q[0], 2), q[1], q[2]) not in have]
    print(f"\n{len(caps)} captures; planned {len(PLAN)}; missing: {missing if missing else 'none'}")
    if missing:
        sys.exit(1)


if __name__ == '__main__':
    main()
