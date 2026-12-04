"""Demo mode: stop, listen, turn, drive. Seek a beacon placed anywhere in front and stop close to it.

Each cycle the rover stands still while the horn sweeps -60..+60 deg (firmware dither 10 deg around
the centres -50..+50). A quadratic fit of ln A against horn angle gives the bearing (vertex) and the
loudness at that bearing. Loudness against two calibration points gives a rough range. The rover then
turns (full-lock arc, forward when far, reverse when close) or drives a pursuit arc a fraction of the way
in, stops, and listens again. It arrives when the loudness reaches the level recorded at the stop
distance. Sensing errors (room reflections, range-law error) are corrected by the next scan.

Firmware: unchanged esp32_acoustic_v2 (commands P, D, S). Motors: SunFounder picar via
rover.hardware.open_picar. Steering/speed tables come from the base config (Config/measured_config.json).
Calibration values are stored in Config/demo_cal.json.

  python3 -m rover.demo horn                      # hold the horn at 0 deg to line it up
  python3 -m rover.demo wheels                    # steering sign check, wheels straight at the end
  python3 -m rover.demo drive-test --seconds 2    # measure m/s at the drive PWM
  python3 -m rover.demo scan --n 3                # stationary scans, bearing + loudness
  python3 -m rover.demo calib-stop --distance 0.30  # speaker dead ahead: stop loudness + horn zero
  python3 -m rover.demo calib-zero                # (optional) horn zero only
  python3 -m rover.demo calib-far --distance 1.00
  python3 -m rover.demo run --dry                 # scans and decisions, no motion
  python3 -m rover.demo run                       # the demo
  python3 -m rover.demo run --speedy              # drive while measuring once the beacon is ahead
  python3 -m rover.demo run --speedy --follow     # chase a moving beacon (rover2: Tools/target_drive.py)
  python3 -m rover.demo run --speedy --dry        # no motion: the horn locks on and follows the speaker by hand
  python3 -m rover.demo run --continuous          # approach without stopping to sweep, stop at the beacon
  python3 -m rover.demo run --cruise              # follow without ever stopping to sweep (sweeps while creeping)
"""
import argparse
import csv
import json
import math
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
CAL_PATH = ROOT/'Config'/'demo_cal.json'
BASE_CONFIG = ROOT/'Config'/'measured_config.json'

DEFAULTS = {
    'scan_delta_deg': 10.,                          # firmware dither during a sweep
    'scan_centers_deg': [-50., -30., -10., 10., 30., 50.],   # captures at -60..+60 every 20 deg
    'settle_ms': 300,                               # servo settle before each capture; shorter settles clip (servo current spikes)
    'horn_zero_deg': 0.,                            # scan bearing that means "dead ahead" (calib-zero)
    'd_stop_m': 0.30,                               # horn pivot to speaker centre at the stop (calib-stop)
    'A_stop': None,                                 # scan loudness at d_stop (calib-stop)
    'd_far_m': None, 'A_far': None,                 # second range point (calib-far)
    'range_exponent': 1.0,                          # A ~ rho^-n, from calib-stop + calib-far
    'drive_pwm': 50,                                # back-wheel PWM for every move
    'speed_fwd_mps': None, 'speed_rev_mps': None,   # measured floor speed at drive_pwm (drive-test)
    'steer_max_deg': 35.,                           # full lock used for turns (table goes to 45)
    'steer_preload_deg': 10.,                       # approach every stop-and-go wheel angle from this far right
    'steer_trim_deg': 10.,                          # added to every wheel command; + = left. Rover1, 4 Dec: drive-test
                                                    # with preload: +2.6 bent 53 cm into 14 cm right, +10 straight
    'reverse_turn_within_m': 1.0,                   # big corrections inside this range are reverse-turns
    'horn_offset_m': 0.13,                          # horn pivot ahead of the rear axle
    'step_frac': 0.6,                               # drive this fraction of (rho_hat - d_stop)
    'min_step_m': 0.05, 'max_step_m': 0.35,
    'turn_threshold_deg': 25.,                      # |bearing| above this -> turn manoeuvre
    'turn_frac': 0.8,                               # turn this fraction of the bearing
    'max_turn_deg': 60.,
    'close_m': 0.60,                                # inside this, turns are made in reverse
    'arrive_max_bearing_deg': 35.,
    'arrive_frac': 0.9,                             # stop at this fraction of A_stop (noise + overshoot margin)
    'close_turn_threshold_deg': 15.,                # inside close_m, smaller heading errors are fixed in reverse
    'arrive_scans': 1,                              # consecutive loud scans needed to stop
    'clip_arrive_frac': 0.3,                        # this share of clipped pairs = too loud = arrived
    'min_captures': 8,
    'max_cycles': 40, 'max_travel_m': 6.0,
    # Far away the reverberant field dominates and its pattern is fixed at each spot: a sweep repeated from the
    # same spot repeats the same error, one taken 15+ cm away is independent. So bearings are fused across spots.
    'fuse_beyond_m': 1.2,                           # estimated range beyond which sweeps are fused (median of the last fuse_n)
    'fuse_n': 3,
    'unsure_weight': .3,                            # (unused since 4 Dec: fusion picks the most confident sweep)
    'probe_step_m': .2,                             # first look unsure: step this far straight and look again
    'edge_min_ratio': 1.25,                         # no-maximum sweep is a real edge only if its loud end beats the other by this
    'edge_turn_deg': 30.,                           # turn for a (fused) past-edge reading
    'align_frac': .7,                               # drive steps turn the chassis by this fraction of the bearing
    # Rover1 data, 4 Dec: below ~0.4 x A_stop (beyond ~0.85 m) sweep bearings are spread over +-80 deg at
    # random and loudness no longer falls with distance: no direction information. There the start alignment
    # is trusted (drive straight); bearings are used only once the beacon is loud enough.
    'far_straight': 1, 'trust_frac': .4, 'far_step_m': .35,
    # run --start-m D: loudness rises only within ~0.5 m on rover1, so it cannot end the straight leg. With the
    # start distance known, odometry drives straight until close_leg_m short of the beacon; acoustics finish it.
    'start_m': 0., 'close_leg_m': .7, 'close_max_step_m': .15,
    # Rover1 4 Dec 17:01: start aim ~20 deg off, the blind leg drove 1.4 m while loudness FELL 14.5 -> 11-13.6.
    # Three guards on the blind (far, keep-heading) leg:
    'far_blind_max_m': 1.05,                        # no --start-m: at most this much blind straight driving, then
                                                    # steer on fused bearings (with --start-m the leg is start_m-close_leg_m)
    'far_agree_n': 3, 'far_agree_deg': 10.,         # far bearings steer once this many clear sweeps from different
    'far_min_contrast': 1.4,                        # spots agree within +-far_agree_deg (room frame); clear = this contrast
    'guess_step_m': .15,                            # unreliable bearing (far blind leg, no clear peak): still steer on the
    'guess_turn_frac': .5, 'guess_max_turn_deg': 20.,   # best guess, but only this far, turning by this fraction of it (capped)
    # run --continuous, while driving (both off: in the simulator each cost 3-5 of 24 arrivals; pair loudness while
    # moving depends on the horn lock, so it is a poor range signal, and on rover1 motor noise adds to that):
    'far_creep': 0,                                 # 1 = creep speed while far (bearing unreliable)
    'track_trend': 0,                               # 1 = falling-loudness arc while driving far (once per run)
    'trend_min_m': .6, 'trend_ratio': .95,          # after this much blind travel, loudness (mean of the last two) below
                                                    # trend_ratio x the leg's first reading: the beacon is not ahead
    'clip_arrive_min_frac': .5,                     # clipping means "arrived" only when already this loud (x A_stop):
                                                    # far-away clipping on rover1 is electrical spikes, not sound
    'sweep_while_moving': 0,                        # 1 = full sweeps while creeping (fails on rover1: motor noise /
                                                    # supply dips left 0-6 usable captures per sweep, 4 Dec)
    'cruise_far_median_n': 5,                       # cruise, far: steer on the median of this many readings (room frame)
    'cruise_far_steer_max_deg': 20.,                # cruise, far: no full-lock arcs on single echo-prone readings
    'follow_resume_frac': 0.45,                     # follow mode: chase again when loudness < this x A_stop (~0.75 m)
    'follow_stop_frac': 0.65,                       # follow mode, after the first arrival: stop chasing here (~0.5 m)
    'servo_wait_s': 0.3, 'stop_wait_s': 0.4,
    # --speedy: drive continuously while the horn dithers around the beacon (lobe switching)
    'speedy_delta_deg': 30.,                        # dither while tracking (wider = less bearing noise)
    'speedy_stop_frac': 0.75,                       # leave tracking at this x A_stop; stop-listen finishes the approach
    'speedy_settle_ms': 300,                        # servo settle while tracking (lower = faster updates, more clipping)
    'speedy_max_bearing_deg': 35.,                  # wider than this: stop and fall back to stop-listen
    'speedy_steer_gain': 1.5,                       # x pure-pursuit steering
    'speedy_steer_ki': 0.15,                        # learns a steering pull while tracking (deg per deg*s)
    'speedy_steer_i_max': 12.,
    'speedy_slow_pwm': 35,                          # PWM inside speedy_slow_within_m
    'speedy_slow_within_m': 0.7,
    'speedy_resume_pairs': 3,                       # follow: quiet pairs in a row before chasing again
    'speedy_max_s': 90.,                            # longest single tracking leg
    # --cruise (follow): never stop to sweep. Full sweeps run while creeping straight; once the bearing is
    # known the horn locks on and the rover speeds up. It stops only when close behind the beacon.
    'cruise_creep_pwm': 35,                         # sweeping, close band, wide-bearing arcs (was 30)
    'cruise_fast_pwm': 70,                          # locked on, beacon roughly ahead and not close (was 50)
    'cruise_fast_max_bearing_deg': 15.,             # wider than this: creep speed while steering in
    'cruise_kick_pwm': 60, 'cruise_kick_s': .15,    # start-from-rest kick (low PWM may not start the car)
    'cruise_creep_min_m': .6,                       # last range below this: sweep standing still (no blind creep)
    'cruise_arc_min_m': .45,                        # beacon wide and closer than this: stop (no orbiting)
    'cruise_wide_max_s': 8.,                        # arcing longer than this without re-centring: sweep again
    'cruise_steer_gain': .6,                        # wheel deg per deg of bearing (pursuit is too weak at 1-2 m)
    'cruise_steer_ki': .04, 'cruise_steer_i_max': 6.,   # small learned pull (a large one weaves)
    # Simulator with a horn as directional as rover1's: the sweep over-reads off-axis (40 -> ~60 deg), on-axis
    # it is right. Unverified on hardware, so off (slope 1); after scans at known +-30/+-45 deg set the slope.
    'cruise_offaxis_knee_deg': 20., 'cruise_offaxis_slope': 1.,   # |beta| beyond the knee is scaled by the slope
}


# ------------------------------------------------------------------ configuration

def load_cal(path=CAL_PATH):
    cfg = dict(DEFAULTS)
    p = Path(path)
    if p.is_file():
        cfg.update(json.loads(p.read_text(encoding='utf-8')))
    return cfg


def save_cal(updates, path=CAL_PATH):
    p = Path(path)
    stored = json.loads(p.read_text(encoding='utf-8')) if p.is_file() else {}
    stored.update(updates)
    stored['updated_local'] = time.strftime('%Y-%m-%d %H:%M:%S')
    p.write_text(json.dumps(stored, indent=2), encoding='utf-8')
    print(f'saved {", ".join(f"{k}={v}" for k, v in updates.items())} -> {p}')


def load_base(path=BASE_CONFIG):
    return json.loads(Path(path).read_text(encoding='utf-8'))


def table_speed(base, pwm):
    table = np.asarray(base['hardware']['speed_table'], float)
    return float(np.interp(pwm, table[:, 1], table[:, 0]))


def drive_speeds(cfg, base):
    """Floor speed at drive_pwm. Uncalibrated: the speed table times the 29 Nov floor ratio (~0.75)."""
    guess = .75*table_speed(base, cfg['drive_pwm'])
    fwd = cfg['speed_fwd_mps'] or guess
    rev = cfg['speed_rev_mps'] or fwd
    return fwd, rev


# ------------------------------------------------------------------ ESP32 link

class Esp:
    """esp32_acoustic_v2 over USB. Every R2 line reports the angles actually used, so pairs are
    classified by the angles they report, never by when a command was sent."""

    def __init__(self, port, settle_ms=80):
        from .link import open_link
        self.ser, _ = open_link(port, f'D1\nP0\nS{int(settle_ms)}')
        self.ser.timeout = .05
        self.buffer = b''

    def send(self, text):
        self.ser.write((text.strip()+'\n').encode('ascii'))

    def set(self, center=None, delta=None):
        # D before P: the firmware clamps P with the current dither.
        if delta is not None:
            self.send(f'D{delta:g}')
        if center is not None:
            self.send(f'P{center:g}')

    def set_settle(self, ms):
        self.send(f'S{int(ms)}')

    def flush(self):
        """Drop pairs queued while the rover was driving (captured in motion, with motor noise)."""
        self.ser.reset_input_buffer()
        self.buffer = b''

    def read_pair(self, timeout=2.5):
        from .sensing import parse_v2
        end = time.monotonic()+timeout
        while time.monotonic() < end:
            self.buffer += self.ser.read(self.ser.in_waiting or 1)
            while b'\n' in self.buffer:
                raw, self.buffer = self.buffer.split(b'\n', 1)
                text = raw.decode('ascii', errors='replace').strip()
                if not text.startswith('R2,'):
                    continue
                f = parse_v2(text)
                if f is None:
                    continue
                seq, tm, tp, te, pm, pp, am, ap, nm, np_, ppm, ppp, flags = f
                return {'seq': seq, 'phi_m': pm, 'phi_p': pp, 'Am': am, 'Ap': ap, 'Nm': nm, 'Np': np_,
                        'pp_m': ppm, 'pp_p': ppp, 'flags': flags}
        return None

    def close(self):
        try:
            self.set(center=0., delta=1.)
        finally:
            self.ser.close()


# ------------------------------------------------------------------ motors

class Car:
    """Open-loop moves: steer, wait for the servo, drive for distance/speed seconds, stop."""

    def __init__(self, cfg, base, dry=False):
        self.cfg, self.base, self.dry = cfg, base, dry
        self.front = self.back = None
        self.travel_m = 0.                              # commanded stop-and-go travel (reported if interrupted)
        if not dry:
            from .hardware import open_picar
            self.front, self.back = open_picar(base['hardware']['picar_database'])
        self.steer(0.)

    def servo(self, steer_deg):
        table = np.asarray(self.base['hardware']['steering_table'], float)
        lim = float(table[-1, 0])
        angle = steer_deg+self.cfg.get('steer_trim_deg', 0.)
        return int(round(np.interp(float(np.clip(angle, -lim, lim)), table[:, 0], table[:, 1])))

    def steer(self, steer_deg, preload=False):
        """preload: first go steer_preload_deg further right, then back, so the linkage slack is always taken
        up from the same side (rover1: trim +4.6 and +8 drove the same path when approached from the left)."""
        self._steer_cmd = steer_deg
        if self.front is None:
            return
        pre = self.cfg.get('steer_preload_deg', 0.)
        if preload and pre:
            self.front.turn(self.servo(steer_deg-pre))
            time.sleep(.2)
        self.front.turn(self.servo(steer_deg))

    def stop(self):
        self._pwm = 0
        if self.back is not None:
            self.back.speed = 0
            self.back.stop()

    def move(self, distance_m, steer_deg, reverse=False):
        fwd, rev = drive_speeds(self.cfg, self.base)
        seconds = abs(distance_m)/(rev if reverse else fwd)
        self.travel_m += abs(distance_m)
        if self.dry:
            return seconds
        try:
            self.steer(steer_deg, preload=True)
            time.sleep(self.cfg['servo_wait_s'])
            if reverse:
                self.back.backward()
            else:
                self.back.forward()
            self.back.speed = int(self.cfg['drive_pwm'])
            time.sleep(seconds)
        finally:
            self.stop()
        time.sleep(self.cfg['stop_wait_s'])
        return seconds

    def speed_at(self, pwm):
        """Floor speed at a PWM, scaled from the calibrated drive speed by the speed table."""
        fwd, _ = drive_speeds(self.cfg, self.base)
        return fwd*table_speed(self.base, pwm)/table_speed(self.base, self.cfg['drive_pwm'])

    def go(self, steer_deg, pwm, preload=False):
        """Keep driving forward (non-blocking) until the next go() or stop(). preload (open-loop straight creeps):
        take up the linkage slack from the right as in move() and drive-test, where the trim was measured, unless
        the car is already rolling at this wheel angle."""
        if self.dry:
            return
        if preload and (getattr(self, '_steer_cmd', None) != steer_deg or not getattr(self, '_pwm', 0)):
            self.steer(steer_deg, preload=True)
        else:
            self.steer(steer_deg)
        self.back.forward()
        kick = self.cfg.get('cruise_kick_pwm', 0)
        if not getattr(self, '_pwm', 0) and kick > pwm:      # from rest: short kick so a low PWM starts
            self.back.speed = int(kick)
            time.sleep(self.cfg.get('cruise_kick_s', 0.))
        self.back.speed = int(pwm)

    def close(self):
        self.stop()
        self.steer(0.)


# ------------------------------------------------------------------ sensing

def quality_ok(flags):
    return (int(flags) & 0b0111) == 1


def scan(esp, cfg, reverse=False, timeout_per_pair=2.5, on_pair=None):
    """One sweep. Returns (captures [(phi, A)], stats). Two pairs per centre (the one after the command
    and the one already in flight), so every interior angle gets four captures."""
    delta = float(cfg['scan_delta_deg'])
    # Sweep symmetric about the chassis axis: shift by the horn zero, inside the firmware span [-80, +70].
    centers = [float(np.clip(round(c+cfg['horn_zero_deg']), -80+delta, 70-delta)) for c in cfg['scan_centers_deg']]
    centers = list(dict.fromkeys(centers))
    if reverse:
        centers = centers[::-1]
    esp.flush()
    esp.set(delta=delta, center=centers[0])
    caps, stats = [], {'pairs': 0, 'valid': 0, 'clipped': 0, 'max_pp': 0, 'timeouts': 0}
    idx, remaining_after_last = 0, None
    started = False
    skip = 1          # the pair in flight when the command went out may have started while moving
    while True:
        pair = esp.read_pair(timeout_per_pair)
        if pair is not None and skip:
            skip -= 1
            continue
        if pair is None:
            stats['timeouts'] += 1
            if stats['timeouts'] >= 3:
                break
            esp.set(delta=delta, center=centers[min(idx, len(centers)-1)])
            continue
        center, half = (pair['phi_m']+pair['phi_p'])/2, (pair['phi_p']-pair['phi_m'])/2
        if abs(half-delta) > .6:
            continue                      # pair started before the sweep command
        if not started:
            if abs(center-centers[0]) > .6:
                continue
            started = True
        stats['pairs'] += 1
        if on_pair is not None:
            on_pair(pair)
        stats['max_pp'] = max(stats['max_pp'], pair['pp_m'], pair['pp_p'])
        if pair['flags'] & 2:
            stats['clipped'] += 1
        if quality_ok(pair['flags']):
            stats['valid'] += 1
            caps += [(pair['phi_m'], pair['Am']), (pair['phi_p'], pair['Ap'])]
        if remaining_after_last is not None:
            remaining_after_last -= 1
            if remaining_after_last <= 0:
                break
            continue
        if idx < len(centers) and abs(center-centers[idx]) <= .6:
            idx += 1
            if idx < len(centers):
                esp.set(center=centers[idx])
            else:
                remaining_after_last = 1  # the in-flight pair at the last centre
    return caps, stats


def analyze(caps, cfg, stats=None):
    """Bearing (deg, + = left, relative to the chassis axis) and loudness from one sweep.

    ln A(phi) ~ c0 + c1 x + c2 x^2 with x = phi/60, fitted by least squares on the per-angle means.
    The vertex is the bearing; a fit with no maximum inside the sweep points to its louder edge."""
    stats = stats or {}
    out = {'ok': False, 'n': len(caps), 'edge': False, 'beta': 0., 'A': 0., 'clip_frac': 0., 'profile': {}}
    if stats.get('pairs'):
        out['clip_frac'] = stats['clipped']/stats['pairs']
    good = [(p, a) for p, a in caps if a > 0]
    if len(good) < cfg['min_captures']:
        out['reason'] = 'too_few_captures'
        return out
    angles = sorted({round(p) for p, _ in good})
    if len(angles) < 4:
        out['reason'] = 'too_few_angles'
        return out
    means, counts = [], []
    for ang in angles:
        vals = [math.log(a) for p, a in good if round(p) == ang]
        means.append(float(np.mean(vals)))
        counts.append(len(vals))
        out['profile'][ang] = float(np.exp(np.mean(vals)))
    x = np.asarray(angles, float)/60.
    y = np.asarray(means)
    w = np.sqrt(np.asarray(counts, float))
    X = np.column_stack([np.ones_like(x), x, x*x])
    c0, c1, c2 = np.linalg.lstsq(X*w[:, None], y*w, rcond=None)[0]
    lo, hi = x.min(), x.max()
    unsure = False
    ends = (float(np.exp(y[0])), float(np.exp(y[-1])))
    loudest_end = int(np.argmax(y)) in (0, len(y)-1)
    clear_edge = loudest_end and max(ends)/min(ends) >= cfg.get('edge_min_ratio', 1.25)
    if c2 < -1e-3:
        xv = -c1/(2*c2)
        edge = xv < lo-.05 or xv > hi+.05
        if edge and not clear_edge:               # flat parabola peaking outside: not evidence of an edge
            xv, edge, unsure = float(x[int(np.argmax(y))]), False, True
        xv = float(np.clip(xv, lo-1/3, hi+1/3))   # at most 20 deg beyond the swept edge
    elif clear_edge:
        xv = hi if c1 > 0 else lo                   # no maximum, one end clearly loudest: beacon past that edge
        edge = True
        xv = xv+(1/6 if c1 > 0 else -1/6)
    else:
        # No maximum and no clearly louder end (flat or U-shaped, typical far away in a reverberant field):
        # the loudest angle is the best guess, flagged so a single such sweep never drives a big turn.
        xv, edge, unsure = float(x[int(np.argmax(y))]), False, True
    xa = float(np.clip(xv, lo, hi))
    out.update(ok=True, edge=bool(edge), unsure=bool(unsure), beta_scan=60.*xv, c2=float(c2),
               beta=60.*xv-cfg['horn_zero_deg'],
               A=float(np.exp(c0+c1*xa+c2*xa*xa)), A_max=float(max(out['profile'].values())),
               contrast=float(max(out['profile'].values())/min(out['profile'].values())))
    return out


def rho_hat(cfg, A):
    if not cfg.get('A_stop') or A <= 0:
        return float('nan')
    return cfg['d_stop_m']*(cfg['A_stop']/A)**(1./cfg['range_exponent'])


# ------------------------------------------------------------------ decision

def decide(s, cfg, state):
    """Next action from one analysed scan. state carries 'loud' (consecutive loud scans)."""
    beta = s['beta']
    r = rho_hat(cfg, s['A'])
    loud = (s['A'] >= cfg['arrive_frac']*cfg['A_stop']
            or (s['clip_frac'] >= cfg['clip_arrive_frac'] and s['A'] >= cfg['clip_arrive_min_frac']*cfg['A_stop']))
    state['loud'] = state.get('loud', 0)+1 if loud else 0
    L = cfg.get('wheelbase_m', .138)
    turn_radius = L/math.tan(math.radians(cfg['steer_max_deg']))
    if loud and abs(beta) <= cfg['arrive_max_bearing_deg']:
        if state['loud'] >= cfg['arrive_scans']:
            return {'kind': 'arrive', 'rho': r}
        return {'kind': 'wait', 'rho': r}
    # Target position seen from the rear axle (the point the car turns about).
    rr = r if math.isfinite(r) else 1.0
    xt = cfg['horn_offset_m']+rr*math.cos(math.radians(beta))
    yt = rr*math.sin(math.radians(beta))
    beta_axle = math.degrees(math.atan2(yt, xt))
    close = loud or rr <= cfg['close_m']
    threshold = cfg['close_turn_threshold_deg'] if close else cfg['turn_threshold_deg']
    if abs(beta_axle) > threshold or s['edge']:
        turn = min(cfg['max_turn_deg'], cfg['turn_frac']*abs(beta_axle))
        if s['edge']:
            turn = cfg['edge_turn_deg']           # past the edge: the angle is unknown, turn a fixed amount and look
        arc = math.radians(turn)*turn_radius
        side = 1. if beta_axle > 0 else -1.
        # A forward full-lock turn near the beacon can orbit it (the real turning circle is wider than
        # the nominal one): if the last forward turn did not cut the bearing by 10 deg, reverse instead.
        # Only when the beacon is still on the side we turned toward: a side flip is an overshoot, not an orbit.
        last = state.get('last_act')
        orbit = (last is not None and last['kind'] == 'turn' and not last['reverse']
                 and last.get('turn_deg', beta_axle)*beta_axle > 0 and abs(beta) > abs(state.get('last_beta', 0.))-10.)
        if close or rr <= cfg['reverse_turn_within_m'] or orbit:
            # Reversing with the wheels turned the other way swings the nose toward the beacon
            # and opens the distance: the three-point-turn half that cannot overshoot.
            return {'kind': 'turn', 'reverse': True, 'steer': -side*cfg['steer_max_deg'], 'dist': arc,
                    'rho': r, 'turn_deg': side*turn}
        return {'kind': 'turn', 'reverse': False, 'steer': side*cfg['steer_max_deg'], 'dist': arc,
                'rho': r, 'turn_deg': side*turn}
    gap = rr-cfg['d_stop_m']
    step = float(np.clip(cfg['step_frac']*gap, cfg['min_step_m'], cfg['max_step_m']))
    # Pursuit arc through the beacon (curvature 2y/R^2) barely turns the chassis when far (-16 deg at 1.9 m ->
    # -2 deg wheels), leaving the horn on the beacon and the body off it. Also turn the chassis by align_frac of
    # the bearing over the step (heading change = step tan(delta) / L); use whichever steers harder.
    R2 = xt*xt+yt*yt
    pursuit = math.degrees(math.atan(L*2*yt/R2))
    align = math.degrees(math.atan(L*cfg['align_frac']*math.radians(beta_axle)/step))
    steer = align if abs(align) > abs(pursuit) else pursuit
    steer = float(np.clip(steer, -cfg['steer_max_deg'], cfg['steer_max_deg']))
    return {'kind': 'drive', 'reverse': False, 'steer': steer, 'dist': step, 'rho': r}


def far_reading(s, psi, travel, cfg):
    """One far sweep in the room frame; clear = a real peak with enough contrast (direct sound over the room)."""
    clear = not (s['edge'] or s.get('unsure')) and s.get('contrast', 0.) >= cfg['far_min_contrast']
    return {'theta': psi+s['beta'], 'beta': s['beta'], 'A': s['A'], 'travel': travel, 'clear': clear,
            'contrast': s.get('contrast', 0.), 'weak': bool(s['edge'] or s.get('unsure')),
            'edge': bool(s['edge']), 'unsure': bool(s.get('unsure'))}


def most_confident(hist):
    """The reading to steer on from the last few spots: the highest contrast (peak over floor of the sweep, i.e.
    direct sound over the room), unsure or not; the latest wins a tie. Not an average: readings from different
    spots that disagree are different echoes, and their mean points at neither."""
    return max(reversed(hist), key=lambda h: h['contrast'])


def far_agreed(hist, cfg):
    """Room-frame bearing (median) when the last far_agree_n clear sweeps, all from the last far_agree_n+1 spots,
    agree within +-far_agree_deg; else None."""
    n = int(cfg['far_agree_n'])
    clear = [h['theta'] for h in hist[-(n+1):] if h['clear']]
    if len(clear) < n:
        return None
    th = clear[-n:]
    return float(np.median(th)) if max(th)-min(th) <= 2*cfg['far_agree_deg'] else None


def loudness_falling(leg, cfg):
    """Blind-leg readings [far_reading]: True when, after trend_min_m of travel, the mean of the last two loudness
    readings is below trend_ratio x the first. Heading at the beacon from rho, A ~ rho^-n must rise
    ((1.8/1.1)^0.86 = 1.5x over 0.7 m); a fall means the beacon is off to the side or behind."""
    if len(leg) < 3 or leg[-1]['travel']-leg[0]['travel'] < cfg['trend_min_m']:
        return False
    return float(np.mean([h['A'] for h in leg[-2:]])) < cfg['trend_ratio']*leg[0]['A']


def off_axis_pick(hist):
    """Loudness fell while driving straight, so the range is not shrinking (d rho/ds = -cos beta): the beacon is
    well off to the side. Which side: the clearest (most contrast) reading at least 15 deg off; if none, the
    reading furthest off. Returns its room-frame bearing."""
    side = [h for h in hist if abs(h['beta']) >= 15.]
    return (max(side, key=lambda h: h['contrast']) if side else max(hist, key=lambda h: abs(h['beta'])))['theta']


def best_guess(hist, cfg):
    """Room-frame best guess from unreliable far readings [far_reading]: the most confident of the last fuse_n."""
    return most_confident(hist[-int(cfg['fuse_n']):])['theta']


def guess_move(beta, dist, cfg, r=float('nan')):
    """Short drive toward an unreliable bearing: heading change guess_turn_frac x beta (capped at
    guess_max_turn_deg) over dist, so a wrong guess costs little and the next sweep comes from a new spot."""
    turn = float(np.clip(cfg['guess_turn_frac']*beta, -cfg['guess_max_turn_deg'], cfg['guess_max_turn_deg']))
    L = cfg.get('wheelbase_m', .138)
    steer = math.degrees(math.atan(L*math.radians(turn)/dist))
    steer = float(np.clip(steer, -cfg['steer_max_deg'], cfg['steer_max_deg']))
    return {'kind': 'drive', 'reverse': False, 'steer': steer, 'dist': dist, 'rho': r, 'guess_deg': beta}


def far_policy(s, cfg, state, travel, say=print, final=False, speedy=False):
    """Far-away handling shared by run (stop-and-go) and run --continuous, from one standing sweep.
    state: psi (dead-reckoned heading), far_hist, hist (fusion), blind_done. Returns (sweep, why, act):
      why 'far'      : bearing unreliable -> act = short step on the best guess (or straight, guess_step_m 0)
      why 'agree'    : far, but clear sweeps from different spots agree -> sweep carries that bearing, act None
      why 'falling'  : loudness fell on the blind leg -> act = fixed turn toward the clearest off-axis side
      why 'blind_max': blind leg used up -> act None (steer on fused bearings)
      why ''         : not far -> act None"""
    leg = cfg['start_m']-cfg['close_leg_m']-travel        # odometry left on the straight leg (if start_m given)
    if final:
        far = False
    elif cfg['start_m']:
        far = cfg['far_straight'] and not speedy and leg > .02 and s['A'] < cfg['arrive_frac']*cfg['A_stop']
    else:
        far = (cfg['far_straight'] and not speedy and math.isfinite(s['A'])
               and s['A'] < cfg['trust_frac']*cfg['A_stop'])
    far = far and not state.get('blind_done')
    if not far:
        return s, '', None
    psi = state.get('psi', 0.)
    fh = state['far_hist'] = state.get('far_hist', [])+[far_reading(s, psi, travel, cfg)]
    seed = fh[:-1][-(int(cfg['fuse_n'])-1):]
    agreed = far_agreed(fh, cfg)
    if agreed is not None:
        say(f"  far, but the last {int(cfg['far_agree_n'])} clear sweeps agree (room frame): steering on "
            f"{agreed-psi:+.0f} deg")
        return dict(s, beta=agreed-psi, beta_scan=agreed-psi+cfg['horn_zero_deg'], edge=False, unsure=False), 'agree', None
    if loudness_falling(fh, cfg):
        state['blind_done'] = True
        side = math.copysign(1., off_axis_pick(fh)-psi)
        first, last2 = fh[0]['A'], float(np.mean([h['A'] for h in fh[-2:]]))
        say(f"  loudness fell {first:.1f} -> {last2:.1f} over {fh[-1]['travel']-fh[0]['travel']:.2f} m: the beacon "
            f"is well off to the side; turning {cfg['edge_turn_deg']:.0f} deg {'left' if side > 0 else 'right'} "
            f"(clearest off-axis reading), then steering on fused bearings")
        # Same as a past-edge reading: the angle is unknown but large, turn a fixed amount and look again.
        s = dict(s, beta=side*60., beta_scan=side*60.+cfg['horn_zero_deg'], edge=True, unsure=False)
        state['hist'] = seed
        return s, 'falling', decide(s, cfg, state)
    if not cfg['start_m'] and fh[-1]['travel']-fh[0]['travel'] >= cfg['far_blind_max_m']-1e-9:
        state['blind_done'] = True
        say(f"  {cfg['far_blind_max_m']:.2f} m driven blind: steering on fused bearings from here")
        state['hist'] = seed
        return s, 'blind_max', None
    state['hist'] = []
    r = rho_hat(cfg, s['A'])
    step = float(np.clip(cfg['step_frac']*((r if math.isfinite(r) else 1.)-cfg['d_stop_m']),
                         cfg['min_step_m'], cfg['far_step_m']))
    if cfg['start_m']:
        step = float(np.clip(leg, cfg['min_step_m'], cfg['far_step_m']))
    where = (f"straight leg ({leg*100:.0f} cm left)" if cfg['start_m'] else
             f"far (loudness {s['A']:.1f} < {cfg['trust_frac']*cfg['A_stop']:.1f})")
    if cfg['guess_step_m'] > 0:
        g = best_guess(fh, cfg)-psi
        say(f"  {where}: bearing unreliable, best guess {g:+.0f} deg "
            f"(most confident of {min(len(fh), int(cfg['fuse_n']))} spots): short step")
        return s, 'far', guess_move(g, min(step, cfg['guess_step_m']), cfg, r)
    say(f"  {where}: bearing unreliable, keeping the start heading")
    return s, 'far', {'kind': 'drive', 'reverse': False, 'steer': 0., 'dist': step, 'rho': r}


def probe_move(s, cfg, say=print):
    """First look with no clear peak: short step on the best guess (or straight, guess_step_m 0), look again."""
    if cfg['guess_step_m'] > 0:
        say(f"  no clear peak from this spot: short step on the best guess ({s['beta']:+.0f} deg) to look "
            f"from another spot")
        return guess_move(s['beta'], cfg['guess_step_m'], cfg, rho_hat(cfg, s['A']))
    say('  no clear peak from this spot: stepping ahead to look from another spot')
    return {'kind': 'drive', 'reverse': False, 'steer': 0., 'dist': cfg['probe_step_m'], 'rho': rho_hat(cfg, s['A'])}


def fuse(s, cfg, state, say=print):
    """Far away, steer on the most confident of this sweep and the last ones taken at other spots (room-fixed
    directions via the dead-reckoned heading state['psi']), unsure or not; the sweep returned carries that
    reading's bearing and its edge/unsure flags (unsure -> the caller drives a shorter step). Returns (sweep,
    probe) where probe = first look unsure: step and look."""
    r = rho_hat(cfg, s['A'])
    psi = state.get('psi', 0.)
    entry = {'theta': psi+s['beta'], 'beta': s['beta'], 'contrast': s.get('contrast', 0.),
             'weak': bool(s['edge'] or s.get('unsure')), 'edge': bool(s['edge']), 'unsure': bool(s.get('unsure'))}
    if not (math.isfinite(r) and r > cfg['fuse_beyond_m']):
        state['hist'] = [entry]     # close: the direct sound dominates, one sweep is enough
        return s, False
    hist = state['hist'] = (state.get('hist', [])+[entry])[-int(cfg['fuse_n']):]
    if len(hist) == 1:
        return s, entry['weak']
    best = most_confident(hist)
    beta = best['theta']-psi
    flag = ', past edge' if best['edge'] else ', unsure' if best['unsure'] else ''
    say(f"  {len(hist)} spots: most confident {beta:+.0f} deg (contrast {best['contrast']:.2f}{flag}; "
        f"this sweep {s['beta']:+.0f}, contrast {entry['contrast']:.2f})")
    return dict(s, beta=beta, beta_scan=beta+cfg['horn_zero_deg'], edge=best['edge'], unsure=best['unsure'],
                contrast=best['contrast']), False


def shorten(act, dist):
    """Same heading change over a shorter drive (unsure bearing: a wrong one costs less)."""
    if act['kind'] != 'drive' or act['dist'] <= dist:
        return act
    k = math.tan(math.radians(act['steer']))*act['dist']/dist
    return dict(act, dist=dist, steer=float(math.degrees(math.atan(k))))


def heading_change(act, cfg):
    """Dead-reckoned heading change (deg, + = left) of a move: arc length * tan(wheel angle) / wheelbase."""
    if act['kind'] == 'turn':
        return act['turn_deg']
    sgn = -1. if act.get('reverse') else 1.
    return sgn*math.degrees(act['dist']*math.tan(math.radians(act['steer']))/cfg.get('wheelbase_m', .138))


# ------------------------------------------------------------------ speedy: track while driving

def clamp_c2(c2):
    """Curvature of ln A over x = phi/60 from the last sweep; a flat or odd sweep falls back to a typical value."""
    if c2 is None or not math.isfinite(c2) or c2 > -.1:
        return -.35
    return max(c2, -1.5)


def pair_estimate(pair, c2):
    """Bearing (scan frame, deg) and peak loudness from one dithered pair, using the sweep's curvature:
    ln A = P + c2 (x - xb)^2, so ln(Ap/Am) = 4 c2 d (xc - xb) and mean ln A = P + c2((xc - xb)^2 + d^2)."""
    if not quality_ok(pair['flags']) or pair['Am'] <= 0 or pair['Ap'] <= 0:
        return None
    xc = (pair['phi_m']+pair['phi_p'])/120.
    d = (pair['phi_p']-pair['phi_m'])/120.
    if d <= 0:
        return None
    lr = math.log(pair['Ap']/pair['Am'])
    xb = xc-lr/(4*c2*d)
    xb = float(np.clip(xb, xc-.75, xc+.75))           # at most 45 deg from the horn per pair
    mean_ln = .5*(math.log(pair['Ap'])+math.log(pair['Am']))
    peak = mean_ln-c2*((xc-xb)**2+d*d)
    return 60.*xb, math.exp(peak)


def pursuit_steer(cfg, beta, r, gain=1.):
    rr = r if math.isfinite(r) else 1.
    xt = cfg['horn_offset_m']+rr*math.cos(math.radians(beta))
    yt = rr*math.sin(math.radians(beta))
    steer = gain*math.degrees(math.atan(cfg.get('wheelbase_m', .138)*2*yt/(xt*xt+yt*yt)))
    return float(np.clip(steer, -cfg['steer_max_deg'], cfg['steer_max_deg']))


def lock_horn(esp, cfg, beta_scan):
    delta = float(cfg['speedy_delta_deg'])
    esp.set(delta=delta, center=float(np.clip(round(beta_scan), -80+delta, 70-delta)))


def dither_pairs(esp, cfg, c2, beta_scan, max_bad=3, stats=None):
    """Generator of (beta_scan_hat, A_hat, A_last, valid_count, pair) while the horn re-centres on the beacon.
    Two-pair mean of the bearing cancels the alternating capture-order bias; loudness is a 3-pair median."""
    delta = float(cfg['speedy_delta_deg'])
    esp.flush()
    lock_horn(esp, cfg, beta_scan)
    betas, amps, bad, skip = [], [], 0, 1
    while True:
        pair = esp.read_pair(2.5)
        if pair is None:
            bad += 1
            if bad >= max_bad:
                return
            continue
        if skip:
            skip -= 1
            continue
        if abs((pair['phi_p']-pair['phi_m'])/2-delta) > .6:
            continue
        if stats is not None:
            stats['pairs'] = stats.get('pairs', 0)+1
            stats['clipped'] = stats.get('clipped', 0)+bool(pair['flags'] & 2)
        est = pair_estimate(pair, c2)
        if est is None:
            bad += 1
            if bad >= max_bad:
                return
            continue
        bad = 0
        betas = (betas+[est[0]])[-2:]
        amps = (amps+[est[1]])[-3:]
        b_hat, a_hat = float(np.mean(betas)), float(np.median(amps))
        lock_horn(esp, cfg, b_hat)
        yield b_hat, a_hat, est[1], len(amps), pair


def track(esp, car, cfg, c2, beta_scan, say=print, log=None, stop_frac=None, cruise=False, guard=None):
    """Drive continuously toward the beacon. Returns ('near'|'wide'|'lost'|'limit', travel_m, beta_scan, A).

    cruise: a wide bearing is driven out as a creep-speed full-lock arc with the horn still locked ('wide' only
    when the beacon is too close to arc safely, or the arc lasts too long); speed is creep inside the slow band or
    off-axis, fast when locked roughly ahead; after 'lost'/'limit' the car keeps creeping (the caller sweeps).
    guard (continuous and cruise, a dict kept for the whole run): while far (loudness < trust_frac x A_stop) creep speed only; and if the loudness
    (median of 5 pairs) falls below trend_ratio x its value at the start of the far stretch after trend_min_m, arc
    edge_turn_deg toward the side the bearings lean to, still driving, then carry on. Once per run, as in run
    (single dither pairs are noisier than sweeps: repeated arcs in a reflective room burn the travel budget)."""
    c2 = clamp_c2(c2)
    if cfg['speedy_settle_ms'] != cfg['settle_ms']:
        esp.set_settle(cfg['speedy_settle_ms'])
    travel, wide, t_last, dt_pair, t_wide = 0., 0, None, None, None
    psi, cmd, world = 0., (0., 0), []     # dead-reckoned heading, last (steer, pwm), room-frame bearings
    b_scan, a_hat = beta_scan, float('nan')
    pstats = {}
    t0 = clock(esp)
    outcome, keep_moving = 'lost', False
    trend, forced = [], None              # guard: far (travel, A) samples; (side, psi at start) of a forced arc
    say(f"  >> tracking while driving (horn dither +-{cfg['speedy_delta_deg']:.0f} deg)")
    try:
        for n, (b_scan, a_hat, a_last, k, pair) in enumerate(dither_pairs(esp, cfg, c2, beta_scan, stats=pstats)):
            now = clock(esp)
            beta = b_scan-cfg['horn_zero_deg']
            r = rho_hat(cfg, a_hat)
            dt_pair = None if t_last is None else now-t_last
            if dt_pair is not None and car_moving(car):
                travel += car.speed_at(car_moving(car))*dt_pair
                if cmd[1]:
                    psi += math.degrees(car.speed_at(cmd[1])*dt_pair*math.tan(math.radians(cmd[0]))
                                        / cfg.get('wheelbase_m', .138))
            t_last = now
            far = False
            if cruise:
                # Far away single readings swing with the room echo; the echo pattern changes as the rover moves,
                # so steer on the median of the last readings expressed in a room-fixed frame.
                world = (world+[psi+beta])[-int(cfg['cruise_far_median_n']):]
                far = math.isfinite(r) and r > cfg['fuse_beyond_m']
                if far and len(world) >= 3:
                    beta = float(np.median(world))-psi
            # Latest pair, not the median: an early stop costs one confirming sweep, a late one a bump.
            if max(a_hat, a_last) >= (stop_frac or cfg['speedy_stop_frac'])*cfg['A_stop']:
                outcome = 'near'
                break
            wide = wide+1 if (abs(beta) > cfg['speedy_max_bearing_deg'] and not far) else 0
            arc = False
            if wide >= 2:
                if not cruise or (math.isfinite(r) and r < cfg['cruise_arc_min_m']):
                    outcome = 'wide'
                    break
                t_wide = now if t_wide is None else t_wide
                if now-t_wide > cfg['cruise_wide_max_s']:
                    outcome = 'wide'
                    break
                arc = True
            elif wide == 0:
                t_wide = None
            if travel > cfg['max_travel_m'] or now-t0 > cfg['speedy_max_s']:
                outcome = 'limit'
                break
            slow = math.isfinite(r) and r < cfg['speedy_slow_within_m']
            far_a = guard is not None and math.isfinite(a_hat) and a_hat < cfg['trust_frac']*cfg['A_stop']
            if far_a and cfg['track_trend'] and forced is None and not guard.get('falling_done'):
                trend.append((travel, a_hat))
                if len(trend) >= 6 and trend[-1][0]-trend[0][0] >= cfg['trend_min_m']:
                    a0 = float(np.median([t[1] for t in trend[:5]]))
                    a1 = float(np.median([t[1] for t in trend[-5:]]))
                    if a1 < cfg['trend_ratio']*a0:
                        lean = (float(np.median(world))-psi) if world else beta
                        forced = (1. if lean >= 0 else -1., psi)
                        guard['falling_done'] = True
                        say(f"     loudness fell {a0:.1f} -> {a1:.1f} over {trend[-1][0]-trend[0][0]:.2f} m driving: "
                            f"the beacon is off to the side; arcing {cfg['edge_turn_deg']:.0f} deg "
                            f"{'left' if forced[0] > 0 else 'right'} without stopping")
                        if log:
                            log({'kind': 'track_falling', 'A0': a0, 'A1': a1, 'side': forced[0], 'travel_m': travel})
                        trend = []
            elif not far_a:
                trend = []
            if forced is not None and abs(psi-forced[1]) >= cfg['edge_turn_deg']:
                forced = None
            if cruise:
                pwm = (cfg['cruise_creep_pwm'] if slow or arc or abs(beta) > cfg['cruise_fast_max_bearing_deg']
                       else cfg['cruise_fast_pwm'])
            else:
                pwm = cfg['speedy_slow_pwm'] if slow else cfg['drive_pwm']
            if (far_a and cfg['far_creep']) or forced is not None:
                pwm = cfg['cruise_creep_pwm']                          # far / unsure: slower, not stopping
            if forced is not None:
                steer = forced[0]*cfg['steer_max_deg']                 # falling loudness: arc toward that side
            elif arc:
                steer = math.copysign(cfg['steer_max_deg'], beta)      # full lock toward the beacon, no wind-up
            else:
                ki, i_max = ((cfg['cruise_steer_ki'], cfg['cruise_steer_i_max']) if cruise
                             else (cfg['speedy_steer_ki'], cfg['speedy_steer_i_max']))
                # Integral term: a steady bearing while driving means the wheels pull; learn the offset (kept per run).
                if car_moving(car) and dt_pair is not None:
                    car._steer_i = float(np.clip(getattr(car, '_steer_i', 0.)+ki*beta*dt_pair, -i_max, i_max))
                p_term = (cfg['cruise_steer_gain']*beta if cruise
                          else pursuit_steer(cfg, beta, r, cfg['speedy_steer_gain']))
                lim = cfg['cruise_far_steer_max_deg'] if far else cfg['steer_max_deg']
                steer = float(np.clip(p_term+getattr(car, '_steer_i', 0.), -lim, lim))
            car.go(steer, pwm)
            cmd = (steer, pwm)
            set_moving(car, pwm)
            say(f"     bearing {beta:+5.1f} deg, ~{r:.2f} m, wheels {steer:+3.0f} deg "
                f"{'(arc toward the beacon)' if arc else '(learned pull %+.0f)' % getattr(car, '_steer_i', 0.)}, PWM {pwm}")
            if log:
                log({'kind': 'track', 'beta': beta, 'A': a_hat, 'rho': r, 'steer': steer, 'pwm': pwm,
                     'flags': pair['flags'], 'travel_m': travel})
        keep_moving = cruise and outcome in ('lost', 'limit')
    finally:
        if keep_moving:
            car.go(0., cfg['cruise_creep_pwm'], preload=True)
            set_moving(car, cfg['cruise_creep_pwm'])
        else:
            car.stop()
            set_moving(car, 0)
        if cfg['speedy_settle_ms'] != cfg['settle_ms']:
            esp.set_settle(cfg['settle_ms'])
    why = {'near': 'loud enough: confirming', 'wide': 'beacon off to the side',
           'lost': 'signal lost', 'limit': 'leg limit'}[outcome]
    if cruise and outcome == 'near':
        why = 'close behind the beacon'
    say(f"  << {'creeping on' if keep_moving else 'stopped'} ({why}), ~{travel*100:.0f} cm driven, "
        f"{pstats.get('clipped', 0)}/{pstats.get('pairs', 0)} pairs clipped")
    return outcome, travel, b_scan, a_hat


def hold(esp, cfg, c2, beta_scan, say=print):
    """Follow mode, parked: keep the horn locked on the beacon. Returns (beta_scan, A, 'away'|'wide') once it
    has moved away or off to the side, or None if the lock is lost."""
    c2 = clamp_c2(c2)
    if cfg['speedy_settle_ms'] != cfg['settle_ms']:
        esp.set_settle(cfg['speedy_settle_ms'])
    quiet = wide = 0
    try:
        for n, (b_scan, a_hat, _, k, _) in enumerate(dither_pairs(esp, cfg, c2, beta_scan, max_bad=6)):
            beta = b_scan-cfg['horn_zero_deg']
            quiet = quiet+1 if a_hat < cfg['follow_resume_frac']*cfg['A_stop'] else 0
            wide = wide+1 if abs(beta) > cfg['speedy_max_bearing_deg'] else 0
            if n % 6 == 0:
                say(f"     holding: bearing {beta:+.0f} deg, ~{rho_hat(cfg, a_hat):.2f} m")
            if wide >= cfg['speedy_resume_pairs']:
                return b_scan, a_hat, 'wide'
            if quiet >= cfg['speedy_resume_pairs']:
                return b_scan, a_hat, 'away'
    finally:
        if cfg['speedy_settle_ms'] != cfg['settle_ms']:
            esp.set_settle(cfg['settle_ms'])
    return None


def clock(esp):
    return esp.w.time if getattr(esp, 'simulated', False) else time.monotonic()


def car_moving(car):
    return getattr(car, '_pwm', 0)


def set_moving(car, pwm):
    car._pwm = pwm


# ------------------------------------------------------------------ display

def bar_profile(profile, beta_scan=None, width=28):
    if not profile:
        return ''
    top = max(profile.values())
    bottom = min(profile.values())
    lines = []
    for ang in sorted(profile, reverse=True):            # left (+) at the top
        frac = (profile[ang]-bottom)/(top-bottom) if top > bottom else 1.
        mark = ' <' if beta_scan is not None and abs(ang-beta_scan) <= 10 else ''
        lines.append(f'   {ang:+4.0f} deg |{"#"*int(round(4+frac*(width-4))):<{width}}| {profile[ang]:6.1f}{mark}')
    return '\n'.join(lines)


def describe(s, cfg):
    if not s['ok']:
        return f"no usable sweep ({s.get('reason')}, {s['n']} captures, clip {100*s['clip_frac']:.0f} %)"
    side = 'left' if s['beta'] > 2 else 'right' if s['beta'] < -2 else 'ahead'
    r = rho_hat(cfg, s['A'])
    rtxt = f'~{r:.2f} m' if math.isfinite(r) else 'range uncalibrated'
    return (f"bearing {s['beta']:+5.1f} deg ({side}){' [past sweep edge]' if s['edge'] else ''}"
            f"{' [unsure: no clear peak]' if s.get('unsure') else ''}, "
            f"loudness {s['A']:.1f} -> {rtxt}, contrast {s['contrast']:.2f}, clip {100*s['clip_frac']:.0f} %")


# ------------------------------------------------------------------ run loop

def offaxis_correct(cfg, beta):
    """Undo the sweep's off-axis over-read: |beta| beyond the knee scaled by the slope (on-axis unchanged)."""
    knee, slope = cfg['cruise_offaxis_knee_deg'], cfg['cruise_offaxis_slope']
    return beta if abs(beta) <= knee else math.copysign(knee+slope*(abs(beta)-knee), beta)


def creep_scan(esp, car, cfg, reverse, creep, stop_level=None):
    """Full sweep with the car creeping straight (creep=True) or standing. Any pair as loud as the follow stop
    level stops the car at once (off-axis captures only under-read, so this never stops late for the beacon)."""
    stop_level = stop_level or cfg['follow_stop_frac']*cfg['A_stop']

    def guard(pair):
        if car_moving(car) and max(pair['Am'], pair['Ap']) >= stop_level:
            car.stop()
            set_moving(car, 0)

    if creep:
        car.go(0., cfg['cruise_creep_pwm'], preload=True)
        set_moving(car, cfg['cruise_creep_pwm'])
    elif car_moving(car):
        car.stop()
        set_moving(car, 0)
    return scan(esp, cfg, reverse=reverse, on_pair=guard)


def run_cruise(esp, car, cfg, log=None, say=print, max_cycles=None, finish=False):
    """Follow mode that never stops to sweep.

    sweep: full sweep while creeping straight (standing only if the last range was close or two sweeps failed)
    track: horn locked on the beacon, fast when it is roughly ahead, creep inside the slow band, full-lock arc
           when it is wide
    hold : stopped close behind the beacon, horn locked on it, until it moves away (or off to the side)
    turn : beacon wide and too close to arc: one reverse-turn, then hold again"""
    mode, b, a = 'sweep', None, float('nan')
    last_r, lost, cycles, travel, turns = float('nan'), 0, 0, 0., 0
    reverse_sweep = False
    max_cycles = max_cycles or 10**9
    # finish (run --continuous): approach a fixed beacon and stop at the calibrated stop level (ARRIVED, done)
    near_frac = cfg['arrive_frac'] if finish else cfg['follow_stop_frac']
    near = near_frac*cfg['A_stop']
    fstate = {'psi': 0., 'hist': []}      # sweep fusion; cleared whenever the heading changes (tracking, turns)
    # run --continuous and --cruise keep moving: a standing sweep only to (re)acquire, then it drives with the horn locked on
    # the sweep's most confident reading (unsure or not). Optional moving forms of run's far rules: far_creep,
    # track_trend (both off by default, see DEFAULTS).
    if cfg['start_m'] and cfg['far_straight']:
        leg = cfg['start_m']-cfg['close_leg_m']
        if leg > .02:
            say(f"  straight leg: {leg*100:.0f} cm in one go at the start heading, then listening for direction")
            car.move(leg, 0.)
            set_moving(car, 0)
            travel += leg
    c2 = None
    while cycles < max_cycles:
        if finish and travel > cfg['max_travel_m']:
            car.stop()
            set_moving(car, 0)
            say(f"  travel budget used up ({travel:.1f} m): stopping")
            return {'outcome': 'travel_limit', 'cycles': cycles, 'travel_m': travel}
        if mode == 'sweep':
            cycles += 1
            creep = (bool(cfg['sweep_while_moving']) and lost < 2
                     and not (math.isfinite(last_r) and last_r < cfg['cruise_creep_min_m']))
            caps, stats = creep_scan(esp, car, cfg, reverse_sweep, creep, stop_level=near)
            reverse_sweep = not reverse_sweep
            s = analyze(caps, cfg, stats)
            say(f"[sweep {cycles:2d}{', creeping' if creep else ''}] {describe(s, cfg)}")
            if log:
                log({'cycle': cycles, 'kind': 'sweep', 'creep': creep,
                     **{k: v for k, v in s.items() if k != 'profile'}, **stats})
            if not s['ok']:
                if (stats['pairs'] and stats['clipped']/stats['pairs'] >= cfg['clip_arrive_frac']
                        and math.isfinite(a) and a >= cfg['clip_arrive_min_frac']*cfg['A_stop']):
                    say('  too loud to sweep (clipping): beacon is close, holding')
                    car.stop()
                    set_moving(car, 0)
                    mode, b, a, last_r = 'hold', cfg['horn_zero_deg'], float('inf'), 0.
                    continue
                lost += 1
                if lost >= 2 and car_moving(car):
                    car.stop()
                    set_moving(car, 0)
                    say('  no beacon in two sweeps: standing still to listen')
                if lost >= 6:
                    return {'outcome': 'no_signal', 'cycles': cycles, 'travel_m': travel}
                continue
            lost = 0
            if s.get('c2') is not None:
                c2 = s['c2']
            # Sweeps are taken creeping straight (heading constant), each from a new spot: fuse them far away.
            s, probe = fuse(s, cfg, fstate, say)
            if probe:
                say(f"  no clear peak: driving on the best guess ({s['beta']:+.0f} deg), listening while moving")
            beta_c = offaxis_correct(cfg, s['beta'])
            if abs(beta_c-s['beta']) >= 1:
                say(f"  off-axis: steering on {beta_c:+.0f} deg (sweep over-reads past {cfg['cruise_offaxis_knee_deg']:.0f} deg)")
            b, a = beta_c+cfg['horn_zero_deg'], s['A']
            last_r = rho_hat(cfg, a)
            mode = 'hold' if a >= near else 'track'
            if mode == 'hold':
                car.stop()
                set_moving(car, 0)
                say('  close behind the beacon: holding, horn locked on it')
        elif mode == 'track':
            # heading changes by an unknown amount while tracking: start a new room frame afterwards
            fstate.update(hist=[], far_hist=[], psi=0.)
            leg_cfg = dict(cfg, max_travel_m=max(.2, cfg['max_travel_m']-travel)) if finish else cfg
            out, d, b, a = track(esp, car, leg_cfg, c2, b, say, log, stop_frac=near_frac, cruise=True, guard=fstate)
            travel += d
            last_r = rho_hat(cfg, a) if math.isfinite(a) else last_r
            if out == 'near':
                mode = 'hold'
            elif out == 'limit' and math.isfinite(a):
                mode = 'track'          # leg limit with the lock intact: next leg on the same bearing
            elif out == 'wide' and math.isfinite(a) and math.isfinite(last_r) and last_r < cfg['cruise_arc_min_m']:
                mode = 'turn'
            else:
                mode = 'sweep'          # lost / arc too long: re-acquire, still creeping
        elif mode == 'hold' and finish:
            # Close: finish exactly like run (standing sweeps, short steps, ARRIVED only from a full sweep at the
            # stop level). A single dither pair while driving can spike to the stop level ~0.3 m early.
            car.stop()
            set_moving(car, 0)
            say('  close: finishing like run (stand, sweep, short steps) so the stop distance is the same')
            res = run_demo(esp, car, dict(cfg, max_travel_m=max(.3, cfg['max_travel_m']-travel)), log=log,
                           say=say, max_cycles=max(5, cfg['max_cycles']-cycles), final=True)
            res['cycles'] = cycles+res.get('cycles', 0)
            res['travel_m'] = travel+res.get('travel_m', 0.)
            return res
        elif mode == 'hold':
            res = hold(esp, cfg, c2, b, say)
            if res is None:
                mode = 'sweep'
                continue
            b, a, why = res
            last_r = rho_hat(cfg, a)
            if why == 'away':
                say('  beacon moved away: following')
                turns, mode = 0, 'track'
            elif math.isfinite(last_r) and last_r < cfg['cruise_arc_min_m']:
                mode = 'turn'
            else:
                turns, mode = 0, 'track'          # wide but far enough: track arcs toward it
        elif mode == 'turn':
            turns += 1
            beta = b-cfg['horn_zero_deg']
            act = decide({'beta': beta, 'A': a, 'clip_frac': 0., 'edge': False}, cfg, {'loud': 0})
            if turns > 3 or act['kind'] != 'turn':
                mode = 'hold' if act['kind'] in ('arrive', 'wait') else 'sweep'
                continue
            verb = 'reverse-turn' if act['reverse'] else 'turn'
            say(f"  beacon close and to the side ({beta:+.0f} deg): {verb} {act['dist']*100:.0f} cm, "
                f"wheels {act['steer']:+.0f} deg")
            car.move(act['dist'], act['steer'], reverse=act['reverse'])
            set_moving(car, 0)
            b, mode = b-act['turn_deg'], 'hold'
    return {'outcome': 'max_cycles', 'cycles': cycles, 'travel_m': travel}


def run_demo(esp, car, cfg, follow=False, log=None, say=print, max_cycles=None, speedy=False, cruise=False,
             continuous=False, final=False):
    """Main loop; returns a summary dict. esp/car may be the real classes or simulator stand-ins.
    final: already close (continuous handed over): no straight leg, short steps only."""
    if cruise or continuous:
        return run_cruise(esp, car, cfg, log=log, say=say, max_cycles=max_cycles, finish=continuous and not cruise)
    state = {'loud': 0}
    reverse_sweep, lost, travel, cycles = False, 0, 0., 0
    arrived = False
    result = {'outcome': 'max_cycles'}
    max_cycles = max_cycles or (10**9 if follow else cfg['max_cycles'])

    def chase(b, holding=False):
        """Speedy legs. After the first arrival in follow mode: catch up, hold with the horn locked, chase
        again; when the beacon goes wide, turn on the locked bearing. A full sweep only if the lock is lost."""
        nonlocal travel
        quick_turns = 0
        while True:
            if holding:
                res = hold(esp, cfg, state.get('c2'), b, say)
                if res is None:
                    return 'lost'
                b, a, why = res
                out = 'wide' if why == 'wide' else 'go'
                if why == 'away':
                    say('  beacon moved away: chasing')
                holding = False
            else:
                out, d, b, a = track(esp, car, cfg, state.get('c2'), b, say, log,
                                     stop_frac=cfg['follow_stop_frac'] if state.get('arrived_once') else None)
                travel += d
            if out == 'near':
                if not (follow and state.get('arrived_once')):
                    return out
                say('  close behind the beacon: holding, horn locked on it')
                holding = True
                continue
            if out == 'wide':
                quick_turns += 1
                if quick_turns > 3 or not math.isfinite(a):
                    return out
                beta = b-cfg['horn_zero_deg']
                act = decide({'beta': beta, 'A': a, 'clip_frac': 0., 'edge': False}, cfg, {'loud': 0})
                if act['kind'] == 'turn':
                    verb = 'reverse-turn' if act['reverse'] else 'turn'
                    say(f"  quick {verb} on the locked bearing ({beta:+.0f} deg): {act['dist']*100:.0f} cm, "
                        f"wheels {act['steer']:+.0f} deg")
                    car.move(act['dist'], act['steer'], reverse=act['reverse'])
                    b = b-act['turn_deg']
                elif act['kind'] in ('arrive', 'wait'):
                    holding = True
                continue
            if out == 'go':
                quick_turns = 0
                continue
            return out

    while cycles < max_cycles:
        cycles += 1
        caps, stats = scan(esp, cfg, reverse=reverse_sweep)
        reverse_sweep = not reverse_sweep
        s = analyze(caps, cfg, stats)
        say(f'[scan {cycles:2d}] {describe(s, cfg)}')
        if not s['ok']:
            if (stats['pairs'] and stats['clipped']/stats['pairs'] >= cfg['clip_arrive_frac']
                    and state.get('last_A', 0.) >= cfg['clip_arrive_min_frac']*cfg['A_stop']):
                s.update(ok=True, beta=0., A=float('inf'), edge=False, beta_scan=cfg['horn_zero_deg'])
            else:
                lost += 1
                if log:
                    log({'cycle': cycles, 'kind': 'no_signal', **stats})
                if lost >= 3:
                    result = {'outcome': 'no_signal'}
                    break
                continue
        lost = 0
        if s.get('c2') is not None:
            state['c2'] = s['c2']
        if arrived:
            if s['A'] < cfg['follow_resume_frac']*cfg['A_stop']:
                state['quiet'] = state.get('quiet', 0)+1
            else:
                state['quiet'] = 0
            esp.set(delta=1., center=float(np.clip(s['beta_scan'], -60, 60)))
            if state['quiet'] >= 1:
                say('  beacon moved away: following again')
                arrived, state['loud'], travel = False, 0, 0.
            else:
                if not getattr(esp, 'simulated', False):
                    time.sleep(.5)
                continue
        raw_beta = s['beta']
        state['last_A'] = s['A']
        s, why_far, act = far_policy(s, cfg, state, travel, say, final=final, speedy=speedy)
        probe = False
        if why_far == 'agree':
            act = decide(s, cfg, state)
        elif act is None:
            s, probe = fuse(s, cfg, state, say)
            if probe:
                act = probe_move(s, cfg, say)
            else:
                act = decide(s, cfg, state)
                if (cfg['start_m'] or final) and act['kind'] == 'drive':
                    act['dist'] = min(act['dist'], cfg['close_max_step_m'])   # short steps on the acoustic leg
                if s.get('unsure') and cfg['guess_step_m'] > 0 and act['kind'] == 'drive' and act['dist'] > cfg['guess_step_m']:
                    act = shorten(act, cfg['guess_step_m'])
                    say(f"  unsure bearing: shorter step")
        state['last_act'], state['last_beta'] = act, s['beta']
        if log:
            log({'cycle': cycles, **{k: v for k, v in s.items() if k != 'profile'}, **stats, 'raw_beta': raw_beta,
                 'psi': state.get('psi', 0.), 'far_guard': why_far, **{f'act_{k}': v for k, v in act.items()}})
        if act['kind'] == 'arrive':
            esp.set(delta=1., center=float(np.clip(s['beta_scan'], -60, 60)))   # horn looks at the beacon
            say(f"  ARRIVED: loudness {s['A']:.1f} >= {cfg['arrive_frac']*cfg['A_stop']:.1f} (stop level), "
                f"bearing {s['beta']:+.0f} deg. Horn now points at the beacon.")
            result = {'outcome': 'arrived', 'cycles': cycles, 'travel_m': travel}
            arrived = True
            state['arrived_once'] = True
            if not follow:
                break
            if speedy:
                arrived, state['loud'], travel = False, 0, 0.
                chase(s['beta_scan'], holding=True)
                state['hist'] = []          # heading not dead-reckoned through chase legs
            continue
        if act['kind'] == 'wait':
            say('  loud: confirming with another scan')
            continue
        if not follow and travel+act['dist'] > cfg['max_travel_m']:
            say('  travel budget used up: stopping')
            result = {'outcome': 'travel_limit'}
            break
        if speedy and act['kind'] == 'drive' and s['A'] < cfg['speedy_stop_frac']*cfg['A_stop']:
            chase(s['beta_scan'])
            state['hist'] = []
            continue
        verb = ('reverse-turn' if act['reverse'] else 'turn') if act['kind'] == 'turn' else 'drive'
        extra = f", heading change ~{act['turn_deg']:+.0f} deg" if act['kind'] == 'turn' else ''
        say(f"  {verb}: {act['dist']*100:.0f} cm, wheels {act['steer']:+.0f} deg{extra}")
        car.move(act['dist'], act['steer'], reverse=act['reverse'])
        travel += act['dist']
        state['psi'] = state.get('psi', 0.)+heading_change(act, cfg)
    result.setdefault('cycles', cycles)
    result.setdefault('travel_m', travel)
    return result


# ------------------------------------------------------------------ commands

def need_hw(args):
    try:
        import serial  # noqa: F401
    except ImportError:
        raise SystemExit('pyserial missing: run on the Pi (pip install pyserial)')


def cmd_horn(args, cfg, base):
    need_hw(args)
    esp = Esp(args.port, cfg['settle_ms'])
    try:
        angle = args.angle
        while True:
            esp.set(delta=1., center=angle)
            print(f'horn held at {angle:+.0f} deg (firmware dither +-1 deg, + = left).')
            text = input('angle in deg (e.g. 0, 30, -30), or q to quit: ').strip().lower()
            if text in ('q', 'quit', ''):
                break
            try:
                angle = float(text)
            except ValueError:
                print('not a number')
    finally:
        esp.close()


def cmd_wheels(args, cfg, base):
    car = Car(cfg, base, dry=False)
    try:
        for deg, label in [(args.steer, f'{args.steer:+.0f} deg (+ should point the wheels LEFT)'),
                           (-args.steer, f'{-args.steer:+.0f} deg (should point RIGHT)'), (0., '0 deg (straight)')]:
            car.steer(deg)
            print(f'wheels at {label}: servo {car.servo(deg)}')
            input('  press Enter for the next position...')
    finally:
        car.close()


def fit_trim(tests, L):
    """Straight-drive tests [{trim, kappa}] -> trim that drives straight.
    A constant wheel error d bends the path into an arc of curvature kappa = 2 y / x^2 = tan(d) / L. Wheels that do
    not follow the servo 1:1 (linkage slack, a weak servo, rear motors pushing unequally) make the effective gain
    b = d kappa / d trim differ from the nominal 1/L per rad (or even flip sign), so with two or more trims fit
    kappa = a + b trim and solve kappa = 0; with one, assume the nominal gain."""
    t = np.array([e['trim'] for e in tests], float)
    k = np.array([e['kappa'] for e in tests], float)
    nominal = math.radians(1.)/L                       # curvature per degree of trim if the wheels follow 1:1
    neg, pos = np.flatnonzero(k < 0), np.flatnonzero(k > 0)
    if len(neg) and len(pos):
        # Tests on both sides of straight: the response through the slack is not linear (rover1: servo 84 -> 82
        # swung the path 8x the nominal), so interpolate between the closest pair that brackets straight.
        i, j = min(((i, j) for i in neg for j in pos if t[i] != t[j]), key=lambda ij: abs(t[ij[0]]-t[ij[1]]),
                   default=(None, None))
        if i is not None:
            b = (k[j]-k[i])/(t[j]-t[i])
            if b > 0:
                return float(t[i]-k[i]/b), float(b/nominal), 'bracket'
    if len(t) >= 2 and np.ptp(t) >= 1.:
        b, a = np.polyfit(t, k, 1)
        if b > .1*nominal:                             # more left trim must curve the path more to the left
            return float(-a/b), float(b/nominal), 'fit'
        return float(t[-1]-math.degrees(math.atan(L*k[-1]))), float(b/nominal), 'bad-fit'
    return float(t[-1]-math.degrees(math.atan(L*k[-1]))), 1., 'nominal'


def cmd_drive_test(args, cfg, base):
    if args.trim is not None:
        cfg = dict(cfg, steer_trim_deg=args.trim)      # this test only; the fit below decides what is saved
    car = Car(cfg, base, dry=False)
    try:
        print(f"driving {'backward' if args.reverse else 'forward'} {args.seconds:.1f} s at PWM {cfg['drive_pwm']}, "
              f"wheels {args.steer:+.0f} deg, trim {cfg['steer_trim_deg']:+.1f} deg (servo {car.servo(args.steer)}). "
              f"Mark the start position (rear axle or a wheel).")
        input('Enter to go...')
        car.steer(args.steer, preload=True)
        time.sleep(cfg['servo_wait_s'])
        (car.back.backward if args.reverse else car.back.forward)()
        car.back.speed = int(cfg['drive_pwm'])
        time.sleep(args.seconds)
        car.stop()
    finally:
        car.close()
    text = input('distance travelled along the floor in cm (Enter to skip): ').strip()
    if text:
        x = float(text)/100
        v = x/args.seconds
        key = 'speed_rev_mps' if args.reverse else 'speed_fwd_mps'
        save_cal({key: round(v, 4)}, args.cal)
        print(f'{key} = {v:.3f} m/s (speed table guess was {.75*table_speed(base, cfg["drive_pwm"]):.3f})')
        if not args.reverse and abs(args.steer) < 1e-9:
            side = input('sideways offset of the end point from the straight line in cm, + = ended LEFT, '
                         '- = ended RIGHT (Enter to skip): ').strip()
            if side and x > .1:
                # constant wheel-angle error d bends the path into an arc: y = x^2 tan(d) / (2 L)
                L = cfg.get('wheelbase_m', .138)
                y = float(side)/100
                used = float(cfg.get('steer_trim_deg', 0.))
                pre = float(cfg.get('steer_preload_deg', 0.))
                tests = [] if args.reset else load_cal(args.cal).get('straight_tests', [])
                tests = [e for e in tests if e.get('preload', 0.) == pre]   # slack: only same-side approaches
                tests = (tests+[{'trim': used, 'preload': pre, 'x': round(x, 3), 'y': round(y, 3), 'kappa': round(2*y/(x*x), 4),
                                 'pwm': int(cfg['drive_pwm']), 'when': time.strftime('%Y-%m-%d %H:%M')}])[-6:]
                trim, gain, how = fit_trim(tests, L)
                trim = round(float(np.clip(trim, -15., 15.)), 1)
                if abs(y) <= .01:
                    trim, how = used, 'straight'
                    print(f'within 1 cm of the line: keeping steer_trim_deg {used:+.1f}')
                pull = math.degrees(math.atan(2*L*y/(x*x)))
                print(f'path bent {pull:+.1f} deg of wheel angle at trim {used:+.1f}  ({len(tests)} straight tests on file)')
                if how == 'bracket':
                    print(f'interpolated between the closest tests either side of straight: wheels respond {gain:.2f}x '
                          f'the nominal there -> steer_trim_deg {trim:+.1f} (servo {Car(dict(cfg, steer_trim_deg=trim), base, dry=True).servo(0.)})')
                elif how == 'fit':
                    print(f'fit over trims {sorted({e["trim"] for e in tests})}: wheels respond {gain:.2f}x the '
                          f'nominal -> steer_trim_deg {trim:+.1f}')
                elif how == 'bad-fit':
                    print(f'tests disagree (more left trim did not bend the path left, gain {gain:+.2f}x): one-test '
                          f'estimate steer_trim_deg {trim:+.1f}. Check the floor/marks; start the fit over '
                          f'with --reset if the rover was changed.')
                elif how == 'nominal':
                    print(f'one test, nominal wheel response -> steer_trim_deg {trim:+.1f}. For a fit that also '
                          f'measures how much the wheels respond, run once more with a different trim, e.g. '
                          f'--trim {used+5:+.0f}.')
                save_cal({'steer_trim_deg': trim, 'straight_tests': tests}, args.cal)
                print('Confirm with one more drive-test (no --trim): the offset should be within ~1 cm.')


def repeated_scans(args, cfg, n):
    need_hw(args)
    esp = Esp(args.port, cfg['settle_ms'])
    results = []
    try:
        for i in range(n):
            caps, stats = scan(esp, cfg, reverse=bool(i % 2))
            s = analyze(caps, cfg, stats)
            s['stats'] = stats
            print(f'[scan {i+1}] {describe(s, cfg)}; pairs {stats["pairs"]}, valid {stats["valid"]}, '
                  f'max pp {stats["max_pp"]}')
            if args.verbose or n == 1:
                print(bar_profile(s['profile'], s.get('beta_scan')))
            results.append(s)
    finally:
        esp.close()
    return results


def cmd_scan(args, cfg, base):
    repeated_scans(args, cfg, args.n)


def summarize(results, key):
    vals = np.array([r[key] for r in results if r['ok']])
    if len(vals) == 0:
        raise SystemExit('no usable scans: check the beacon, its volume and the USB port')
    return float(np.median(vals)), float(np.std(vals)), len(vals)


def cmd_calib_zero(args, cfg, base):
    print('Speaker must be DEAD AHEAD on the chassis centre line, 0.5-0.8 m from the horn, facing the rover.')
    cfg = dict(cfg, horn_zero_deg=0.)
    res = repeated_scans(args, cfg, args.n)
    med, sd, k = summarize(res, 'beta_scan')
    print(f'scan bearing with the speaker ahead: median {med:+.1f} deg, sd {sd:.1f} deg over {k} scans')
    if sd > 8:
        print('WARNING: spread > 8 deg. Move the setup away from walls/furniture or repeat.')
    save_cal({'horn_zero_deg': round(med, 1)}, args.cal)


def cmd_calib_stop(args, cfg, base):
    print(f'Speaker dead ahead, horn pivot to speaker centre = {args.distance:.2f} m (this is where the rover will stop).')
    res = repeated_scans(args, cfg, args.n)
    clip = max(r['clip_frac'] for r in res)
    pp = max(r['stats']['max_pp'] for r in res)
    med, sd, k = summarize(res, 'A')
    zero, zsd, _ = summarize(res, 'beta_scan')
    print(f'loudness at {args.distance:.2f} m: median {med:.1f} (sd {sd:.1f}, {k} scans); worst clip {100*clip:.0f} %, max pp {pp}')
    print(f'horn zero (scan bearing of the speaker dead ahead): {zero:+.1f} deg, sd {zsd:.1f} deg')
    if clip > .05 or pp > 3800:
        print('WARNING: the ADC clips this close. Lower the speaker volume (or the mic trimmer) and repeat '
              'calib-stop; then redo calib-far at the same volume.')
    if zsd > 6:
        print('WARNING: horn zero spread > 6 deg: check the horn screw and that nothing moves; repeat.')
    if abs(zero) > 30:
        print('WARNING: horn zero beyond 30 deg: the horn is far off the chassis axis. Re-seat it (demo horn) first.')
    updates = {'A_stop': round(med, 2), 'd_stop_m': args.distance}
    if not args.keep_zero:
        updates['horn_zero_deg'] = round(zero, 1)
    save_cal(updates, args.cal)
    cfg.update(A_stop=med, d_stop_m=args.distance)
    update_exponent(cfg, args.cal)


def cmd_calib_far(args, cfg, base):
    print(f'Speaker dead ahead, horn pivot to speaker centre = {args.distance:.2f} m. Same volume as calib-stop.')
    res = repeated_scans(args, cfg, args.n)
    med, sd, k = summarize(res, 'A')
    print(f'loudness at {args.distance:.2f} m: median {med:.1f} (sd {sd:.1f}, {k} scans)')
    save_cal({'A_far': round(med, 2), 'd_far_m': args.distance}, args.cal)
    cfg.update(A_far=med, d_far_m=args.distance)
    update_exponent(cfg, args.cal)


def update_exponent(cfg, cal):
    if cfg.get('A_stop') and cfg.get('A_far') and cfg.get('d_far_m') and cfg['d_far_m'] > cfg['d_stop_m']:
        n = math.log(cfg['A_stop']/cfg['A_far'])/math.log(cfg['d_far_m']/cfg['d_stop_m'])
        print(f"range exponent n = ln(A_stop/A_far)/ln(d_far/d_stop) = {n:.2f}")
        if not .3 <= n <= 2.:
            print('WARNING: n outside 0.3-2: the two calibrations disagree (volume changed? reflections?). '
                  'Clamped; redo both if possible.')
        save_cal({'range_exponent': round(float(np.clip(n, .3, 2.)), 3)}, cal)


def cmd_run(args, cfg, base):
    if not cfg.get('A_stop'):
        raise SystemExit('run calib-stop first (A_stop is not set)')
    need_hw(args)
    fwd, rev = drive_speeds(cfg, base)
    print(f"demo: stop at loudness {cfg['A_stop']:.1f} (~{cfg['d_stop_m']:.2f} m), horn zero {cfg['horn_zero_deg']:+.1f} deg, "
          f"n {cfg['range_exponent']:.2f}, {fwd:.3f} m/s fwd at PWM {cfg['drive_pwm']}"
          f"{' [speed NOT calibrated]' if not cfg['speed_fwd_mps'] else ''}{', DRY RUN (no motion)' if args.dry else ''}"
          f"{', SPEEDY' if args.speedy else ''}{', FOLLOW' if args.follow else ''}{', CRUISE (follow, no stop-to-sweep)' if args.cruise else ''}{', CONTINUOUS' if args.continuous else ''}"
          f"{', SWEEPS WHILE MOVING' if cfg['sweep_while_moving'] else ''}")
    stamp = time.strftime('%Y%m%dT%H%M%S')
    out = ROOT/'Runs'/time.strftime('%Y-%m-%d')/f'{stamp}_demo{"_cruise" if args.cruise else "_cont" if args.continuous else ""}{"_dry" if args.dry else ""}'
    out.mkdir(parents=True, exist_ok=True)
    (out/'demo_config.json').write_text(json.dumps(cfg, indent=2), encoding='utf-8')
    rows = []
    car = Car(cfg, base, dry=args.dry)
    esp = Esp(args.port, cfg['settle_ms'])
    t0 = time.monotonic()
    try:
        if not args.dry:
            car.steer(0., preload=True)
            time.sleep(cfg['servo_wait_s'])
            esp.set(delta=1., center=float(cfg['horn_zero_deg']))
            print(f"Wheels centred (servo {car.servo(0.)}, trim {cfg.get('steer_trim_deg', 0.):+.1f} deg) and horn at its zero. "
                  f"Check both point straight ahead; if the wheels do not, Ctrl+C and fix with "
                  f"'python3 -m rover.demo set steer_trim_deg=<deg>' (+ = left).")
            input('Rover on the start mark, speaker on, nobody within 1 m of either. Enter to start (Ctrl+C stops)...')
            t0 = time.monotonic()
        result = run_demo(esp, car, cfg, follow=args.follow or args.cruise, speedy=args.speedy, cruise=args.cruise,
                          continuous=args.continuous,
                          log=lambda r: rows.append({'t_s': time.monotonic()-t0, **r}))
    except KeyboardInterrupt:
        result = {'outcome': 'interrupted', 'travel_m': car.travel_m,
                  'cycles': max([r['cycle'] for r in rows if isinstance(r.get('cycle'), int)], default='?')}
        print('\ninterrupted: motors stopped')
    finally:
        car.close()
        try:
            esp.ser.close()     # the horn keeps pointing where it last looked (at the beacon after ARRIVED)
        except Exception:
            pass
    result['elapsed_s'] = round(time.monotonic()-t0, 1)
    if rows:
        keys = sorted({k for r in rows for k in r})
        with (out/'cycles.csv').open('w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=keys)
            w.writeheader()
            w.writerows(rows)
    (out/'summary.json').write_text(json.dumps(result, indent=2, default=float), encoding='utf-8')
    print(f"result: {result['outcome']} after {result.get('cycles', '?')} scans, {result.get('travel_m', 0):.2f} m "
          f"commanded travel, {result['elapsed_s']} s  ->  {out}")


def cmd_set(args, cfg, base):
    updates = {}
    for item in args.pairs:
        if '=' not in item:
            raise SystemExit(f'expected key=value, got {item}')
        key, value = item.split('=', 1)
        if key not in DEFAULTS:
            raise SystemExit(f'unknown setting {key}; known: {", ".join(sorted(DEFAULTS))}')
        updates[key] = float(value)
    if updates:
        save_cal(updates, args.cal)
    cfg = load_cal(args.cal)
    for key in sorted(DEFAULTS):
        print(f'  {key} = {cfg[key]}')


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--port', default='/dev/ttyUSB0')
    p.add_argument('--config', default=str(BASE_CONFIG), help='base config with the hardware tables')
    p.add_argument('--cal', default=str(CAL_PATH))
    sub = p.add_subparsers(dest='cmd', required=True)
    h = sub.add_parser('horn'); h.add_argument('--angle', type=float, default=0.)
    w = sub.add_parser('wheels'); w.add_argument('--steer', type=float, default=30.)
    d = sub.add_parser('drive-test'); d.add_argument('--seconds', type=float, default=2.)
    d.add_argument('--steer', type=float, default=0.); d.add_argument('--reverse', action='store_true')
    d.add_argument('--trim', type=float, default=None, help='steer_trim_deg for this test only (for the trim fit)')
    d.add_argument('--reset', action='store_true', help='forget earlier straight tests before fitting the trim')
    for name, n in [('scan', 1), ('calib-zero', 5), ('calib-stop', 4), ('calib-far', 4)]:
        s = sub.add_parser(name); s.add_argument('--n', type=int, default=n); s.add_argument('--verbose', action='store_true')
        if name in ('calib-stop', 'calib-far'):
            s.add_argument('--distance', type=float, required=True)
        if name == 'calib-stop':
            s.add_argument('--keep-zero', action='store_true', help='do not overwrite horn_zero_deg')
    r = sub.add_parser('run'); r.add_argument('--dry', action='store_true'); r.add_argument('--follow', action='store_true')
    r.add_argument('--speedy', action='store_true', help='drive while measuring once the beacon is roughly ahead')
    r.add_argument('--cruise', action='store_true', help='follow mode that sweeps while creeping and never stops to sweep')
    r.add_argument('--continuous', action='store_true', help='approach a fixed beacon without stopping to sweep')
    r.add_argument('--start-m', type=float, default=0., help='horn-to-beacon start distance: drive straight until '
                   'close_leg_m short of it, then home acoustically')
    r.add_argument('--sweep-moving', action='store_true', help='continuous/cruise: full sweeps while creeping '
                   '(sweep_while_moving=1 for this run only; not saved)')
    st = sub.add_parser('set', help='show settings, or change them: set steer_trim_deg=6 arrive_frac=1.1')
    st.add_argument('pairs', nargs='*')
    args = p.parse_args(argv)
    cfg, base = load_cal(args.cal), load_base(args.config)
    if getattr(args, 'start_m', 0.):
        cfg['start_m'] = args.start_m
    if getattr(args, 'sweep_moving', False):
        cfg['sweep_while_moving'] = 1
    cfg.setdefault('wheelbase_m', base.get('wheelbase', .138))
    {'horn': cmd_horn, 'wheels': cmd_wheels, 'drive-test': cmd_drive_test, 'scan': cmd_scan,
     'calib-zero': cmd_calib_zero, 'calib-stop': cmd_calib_stop, 'calib-far': cmd_calib_far,
     'run': cmd_run, 'set': cmd_set}[args.cmd](args, cfg, base)


if __name__ == '__main__':
    main()
