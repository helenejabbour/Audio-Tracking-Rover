"""Make a variant of the measured config and run the following suite on it.

    python repro/variant.py nominal_speed=0.10
    python repro/variant.py nominal_speed=0.14 desired_range=1.2 --base Config/measured_config_motor.json

Each key=value overrides a top-level key of the base config (values are parsed as JSON). The controller
is redesigned at the new operating point, as rover.validate always designs from the config it is given.
The variant config is written to repro/out/configs/ and kept beside the run for traceability.
"""
import argparse
import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('overrides', nargs='+', help='key=value, e.g. nominal_speed=0.10')
    ap.add_argument('--base', default='Config/measured_config_motor.json')
    ap.add_argument('--seeds', default='12'); ap.add_argument('--seed-start', default='3000')
    a = ap.parse_args()
    cfg = json.loads((ROOT / a.base).read_text())
    tag = []
    for ov in a.overrides:
        k, v = ov.split('=', 1)
        if k not in cfg:
            sys.exit(f'{k} is not a key of {a.base}')
        cfg[k] = json.loads(v); tag.append(f'{k}-{v}')
    out = ROOT / 'repro/out/configs'; out.mkdir(parents=True, exist_ok=True)
    path = out / f'{Path(a.base).stem}__{"__".join(tag)}.json'
    path.write_text(json.dumps(cfg, indent=1))
    print(f'config: {path}')
    sys.exit(subprocess.call([sys.executable, '-m', 'rover.validate', '--config', str(path), '--seeds', a.seeds,
                              '--seed-start', a.seed_start, '--skip-tests'], cwd=ROOT))


if __name__ == '__main__':
    main()
