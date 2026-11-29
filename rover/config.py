from __future__ import annotations

import hashlib
import json
import platform
import subprocess
from datetime import datetime, timezone
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
BASELINE_DIR = 'Data/raw/2026-10-22_E0_baseline'  # legacy static/silence logs used for audit and replay


def load_config(path=None):
    path = Path(path) if path else ROOT / 'Config/simulation.json'
    cfg = json.loads(path.read_text(encoding='utf-8'))
    import math
    for key,value in cfg.items():
        if isinstance(value,(int,float)) and not isinstance(value,bool) and not math.isfinite(value):
            raise ValueError(f'{key} must be finite')
    positive = ('dt', 'desired_range', 'nominal_speed', 'wheelbase', 'max_speed',
                'tau_speed', 'tau_steer', 'measurement_period', 'sigma_deg',
                'amplitude_constant', 'range_exponent', 'dither_deg', 'timeout',
                'braking_deceleration', 'history_seconds')
    for key in positive:
        if not math.isfinite(cfg[key]) or cfg[key] <= 0:
            raise ValueError(f'{key} must be finite and positive')
    if not 0 <= cfg['min_speed'] <= cfg['nominal_speed'] <= cfg['max_speed']:
        raise ValueError('speed limits/nominal speed are inconsistent')
    if cfg['desired_range'] <= cfg['clearance'] + cfg['stop_margin']:
        raise ValueError('desired range must exceed clearance plus stop margin')
    if cfg['pair_gap'] / 2 + cfg['transport_delay'] > cfg['max_measurement_age']:
        raise ValueError('normal measurement age exceeds its acceptance limit')
    if cfg['history_seconds'] <= cfg['max_measurement_age']:
        raise ValueError('observer history is shorter than maximum accepted delay')
    left = cfg.get('horn_limit_left_deg', cfg['horn_limit_deg'])
    if not 0 < left <= cfg['horn_limit_deg']:
        raise ValueError('horn_limit_left_deg must be positive and not exceed horn_limit_deg')
    if cfg['dither_deg'] >= left:
        raise ValueError('dither must leave room for horn pointing')
    if not 0.2 <= cfg.get('bearing_gain_correction', 1.) <= 1.5:
        raise ValueError('bearing_gain_correction (in-room slope kappa) must be within [0.2, 1.5]')
    weights = cfg.get('bin_weights')
    if weights is not None and (not isinstance(weights, list) or not weights or
                                any(not isinstance(w, (int, float)) or not math.isfinite(w) or w < 0 for w in weights)
                                or sum(weights) <= 0):
        raise ValueError('bin_weights must be a non-empty list of non-negative numbers, or null')
    model = cfg.get('bin_model')
    if model is not None:
        keys = ('tone_hz', 'slope_per_deg', 'intercept', 'weight')
        try:
            arrays = [list(map(float, model[k])) for k in keys]
            delta = float(model['delta_deg'])
        except (KeyError, TypeError, ValueError):
            raise ValueError('bin_model needs tone_hz, slope_per_deg, intercept, weight and delta_deg')
        n = len(arrays[0])
        if not n or any(len(x) != n for x in arrays) or not all(math.isfinite(v) for x in arrays for v in x)                 or not 0 < delta <= 60:
            raise ValueError('bin_model arrays must be finite, equal length, with 0 < delta_deg <= 60')
        if any(w < 0 for w in arrays[3]) or not any(w > 0 and s != 0 for w, s in zip(arrays[3], arrays[1])):
            raise ValueError('bin_model weights must be non-negative, with a weighted tone of non-zero slope')
        if any(w > 0 and s == 0 for w, s in zip(arrays[3], arrays[1])):
            raise ValueError('bin_model: a weighted tone has zero slope')
        if cfg.get('bearing_gain_correction', 1.) != 1. or cfg['boresight_deg'] != 0.:
            raise ValueError('bin_model already contains the in-room correction: set bearing_gain_correction=1, boresight_deg=0')
    if cfg.get('range_noise_floor_rel', 0.) < 0:
        raise ValueError('range_noise_floor_rel must be non-negative')
    if not 0 <= cfg.get('range_noise_floor_power', 0.) <= 3 or cfg.get('range_noise_floor_ref_m', 1.) <= 0:
        raise ValueError('range_noise_floor_power must be in [0, 3] and range_noise_floor_ref_m positive')
    if cfg.get('diffuse_amplitude', 0.) < 0 or not 0 < cfg.get('diffuse_min_direct_fraction', .1) < 1:
        raise ValueError('diffuse_amplitude must be >= 0 and diffuse_min_direct_fraction in (0, 1)')
    if not .3 <= cfg.get('odometry_scale', 1.) <= 1.5 or cfg.get('odometry_noise_rel', .15) < 0:
        raise ValueError('odometry_scale must be in [0.3, 1.5] (floor travel per commanded metre), odometry_noise_rel >= 0')
    if cfg.get('stationary_hold_s', 4.) <= cfg['timeout']:
        raise ValueError('stationary_hold_s must exceed the measurement timeout')
    term = cfg.get('terminal_confirm')
    if term is not None:
        try:
            ok = (0 < term['accept_band_m'] < term['pause_band_m'] < cfg['desired_range']-cfg['clearance']
                  and int(term['pairs']) >= 1 and int(term['max_cycles']) >= 1 and term.get('settle_s', .3) >= 0
                  and cfg['min_speed'] <= term['creep_speed'] <= cfg['max_speed'])
        except (KeyError, TypeError):
            ok = False
        if not ok:
            raise ValueError('terminal_confirm needs 0 < accept_band_m < pause_band_m < desired_range - clearance, '
                             'pairs >= 1, max_cycles >= 1, settle_s >= 0 and min_speed <= creep_speed <= max_speed')
    if not 0 < cfg.get('noise_to_amplitude_sd', 1.) <= 1:
        raise ValueError('noise_to_amplitude_sd must be in (0, 1]: it scales the firmware in-band N to an amplitude sd')
    if cfg.get('sim_reported_noise', 1.) <= 0:
        raise ValueError('sim_reported_noise must be positive')
    table = cfg.get('range_bias_table')
    if table is not None:
        t = [tuple(map(float, row)) for row in table]
        if len(t) < 2 or any(len(row) != 2 or not all(math.isfinite(v) for v in row) for row in t) or \
                any(b[0] <= a[0] for a, b in zip(t, t[1:])) or t[0][0] <= 0:
            raise ValueError('range_bias_table must be [[rho_m, ln(A_measured/A_model)], ...] with rho increasing')
    if cfg.get('mission','follow') not in ('follow','approach'):
        raise ValueError('mission must be follow or approach')
    if cfg.get('approach_range_gain',0)<=0 or cfg.get('approach_bearing_gain',0)<=0:
        raise ValueError('approach gains must be positive')
    off = cfg.get('horn_offset_m', 0.)
    if not (isinstance(off, (int, float)) and math.isfinite(off) and 0 <= off < cfg['range_domain'][0]):
        raise ValueError('horn_offset_m (rear axle to horn pivot) must be >= 0 and below the range domain')
    overhang = cfg.get('front_overhang_m')
    if overhang is not None and not 0 <= overhang < cfg['clearance']:
        raise ValueError('clearance is measured from the horn pivot: it must exceed front_overhang_m (pivot to bumper)')
    ad = cfg.get('approach_design')
    if ad is not None:
        try:
            rates = [float(ad['range_rate']), float(ad['bearing_rate'])]
        except (KeyError, TypeError, ValueError):
            raise ValueError('approach_design needs numeric range_rate and bearing_rate (1/s)')
        if not all(math.isfinite(r) and 0 < r <= 5 for r in rates):
            raise ValueError('approach_design rates must be in (0, 5] 1/s')
    if not (0 < cfg['max_steer_deg'] < 60 and 0 < cfg['horn_limit_deg'] <= 85 and
            cfg['clearance'] > 0 and cfg['stop_margin'] >= 0 and cfg['transport_delay'] >= 0 and
            cfg['pair_gap'] > 0 and cfg['amplitude_noise'] >= 0 and cfg['range_noise_floor'] > 0 and
            cfg['bearing_noise_floor_deg'] > 0 and cfg['process_acceleration_noise'] >= 0 and
            cfg['acquire_pairs'] >= 2 and int(cfg['acquire_pairs']) == cfg['acquire_pairs']):
        raise ValueError('invalid physical, uncertainty or acquisition limits')
    return cfg


def create_run(label, config, root=None):
    now = datetime.now(timezone.utc)
    parent = Path(root) if root else ROOT / 'Runs'
    path = parent / now.strftime('%Y-%m-%d') / (now.strftime('%Y%m%dT%H%M%S_%fZ_') + label)
    path.mkdir(parents=True, exist_ok=False)
    (path / 'config.json').write_text(json.dumps(config, indent=2), encoding='utf-8')
    hashes = {}
    # The test suite lives in Local/Tests (gitignored); hash it from there when Tests/ is absent.
    for directory in ('rover', 'Tests', 'Local/Tests', 'Config', 'firmware/esp32_acoustic_v2', 'Matlab'):
        for p in (ROOT / directory).rglob('*'):
            if p.is_file() and p.suffix in ('.py', '.json', '.ino', '.m') and '__pycache__' not in str(p):
                relative=p.relative_to(ROOT)
                hashes[relative.as_posix()] = hashlib.sha256(p.read_bytes()).hexdigest()
                snapshot=path/'source_snapshot'/relative
                snapshot.parent.mkdir(parents=True,exist_ok=True)
                snapshot.write_bytes(p.read_bytes())
    try:
        head = subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=ROOT, text=True).strip()
    except (OSError, subprocess.CalledProcessError):
        head = None
    manifest = {'created_utc': now.isoformat(), 'python': platform.python_version(),
                'platform': platform.platform(), 'git_head': head, 'source_sha256': hashes}
    manifest['input_sha256']={p.relative_to(ROOT).as_posix():hashlib.sha256(p.read_bytes()).hexdigest()
                              for p in (ROOT/BASELINE_DIR).glob('*.csv')}
    (path / 'manifest.json').write_text(json.dumps(manifest, indent=2), encoding='utf-8')
    return path


def write_json(path, data):
    path.write_text(json.dumps(data, indent=2, allow_nan=False), encoding='utf-8')
