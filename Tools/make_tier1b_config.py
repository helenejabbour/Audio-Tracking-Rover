"""Build the Tier 1b trial config (pre-registered in Local/Docs/NEXT_STEPS_SHORT.md, "Tier 1b").

    python3 Tools/make_tier1b_config.py --base BASE.json --odometry-scale 0.78 --out /home/pi/rover1_tier1b.json

BASE is the config with the new per-tone bearing model (rover.bearing_cal proposed_config.json) and the
refitted range law (Tools/fit_range_law.py --power-law --out). This adds the pre-registered Tier 1b
settings, restores the hardware flags of the afternoon trial config (bearing_cal clears hardware_ready),
drops the stale rezero record, and checks the result with load_config and validate_hardware.
"""
import argparse
import json
import sys
from datetime import datetime, timezone
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from rover.config import load_config        # noqa: E402
from rover.hardware import validate_hardware  # noqa: E402

TERMINAL = {'pause_band_m': .10, 'accept_band_m': .02, 'pairs': 3, 'settle_s': .3, 'creep_speed': .052,
            'max_cycles': 3, 'pause_timeout_s': 6.}
FLAGS = ('sensor_holdout_passed', 'actuator_calibration_passed', 'stop_test_passed', 'wheels_lifted_passed')


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--base', required=True); p.add_argument('--out', required=True)
    p.add_argument('--odometry-scale', type=float, required=True,
                   help='floor travel per commanded metre (floor test; Tier 1 taped travel suggests about 0.75)')
    p.add_argument('--skip-hardware-check', action='store_true', help='off the Pi: the SunFounder path only exists there')
    a = p.parse_args(argv)
    raw = json.loads(Path(a.base).read_text(encoding='utf-8'))
    if 'bin_model' not in raw or 'range_law_fit' not in raw:
        p.error('--base needs the new bin_model (rover.bearing_cal) and range_law_fit (Tools/fit_range_law.py --out)')
    raw.pop('bin_model_rezero', None)
    raw['hardware_ready'] = True
    for k in FLAGS:
        raw['hardware'][k] = True
    raw.update(approach_stationary_target=True, odometry_scale=a.odometry_scale, odometry_noise_rel=.15,
               stationary_hold_s=4., terminal_confirm=TERMINAL)
    raw['tier1b'] = {'base': str(Path(a.base).resolve()), 'created_utc': datetime.now(timezone.utc).isoformat(),
                     'note': 'Tier 1b: new bearing model, refitted range law, stationary-target filter, pause-confirm-creep stop'}
    Path(a.out).write_text(json.dumps(raw, indent=2)+'\n', encoding='utf-8')
    cfg = load_config(a.out)
    if not a.skip_hardware_check:
        validate_hardware(cfg)
    print(f"wrote {a.out}: K {cfg['amplitude_constant']:.2f}, n {cfg['range_exponent']:.3f}, odometry_scale "
          f"{cfg['odometry_scale']:.2f}, terminal_confirm on, stationary target on; "
          f"{'hardware check skipped' if a.skip_hardware_check else 'hardware config OK'}")


if __name__ == '__main__':
    main()
