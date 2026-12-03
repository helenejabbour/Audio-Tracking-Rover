#!/usr/bin/env python3
"""Monte Carlo check of rover.demo (stop-listen-turn-drive) against a room model.

The ESP32 and car are replaced by stand-ins with the same methods. The acoustic model is incoherent
(multi-tone power average): direct path with speaker directivity, first-order wall images, a diffuse
floor, horn pattern 0.3 + 0.7 Gaussian (sigma 77 deg, ~10 dB front/back), a smooth position-dependent
level field (residual fringes) and per-capture noise. The horn is mounted with a random offset, which
calib-zero must remove. Moves use odometry scale 0.60-0.95 and steering scale/bias errors.

  python3 Tools/demo_sim.py --trials 200
"""
import argparse
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from rover import demo  # noqa: E402

PAIR_S = .30          # measured pair period at small dither is ~0.3 s
SPEAKER_R = .05       # speaker body radius (m)
BUMPER = .09          # front overhang ahead of the front axle (Config front_overhang_m)
HALF_WIDTH = .08


class World:
    def __init__(self, rng, volume=.6, horn_offset=None, room=True):
        self.rng = rng
        self.K, self.R = 57.4*volume, 22.*volume
        self.horn_offset = rng.uniform(-15, 15) if horn_offset is None else horn_offset
        self.speaker = np.array([0., 0.])
        self.spk_axis = math.pi          # speaker faces -x, toward the start area
        walls = [('x', .7), ('x', -2.6), ('y', 1.7), ('y', -1.9)] if room else []
        self.images = []
        for axis, c in walls:
            p = self.speaker.copy()
            if axis == 'x':  # noqa
                p[0] = 2*c-p[0]
            else:
                p[1] = 2*c-p[1]
            self.images.append((p, rng.uniform(.35, .6)))
        # Smooth level field: a few random plane waves in ln A, sd ~0.08.
        self.field = [(rng.normal(size=2)*2*math.pi/rng.uniform(.25, .6), rng.uniform(0, 2*math.pi)) for _ in range(4)]
        self.pose = np.array([0., 0., 0.])  # rear axle x, y, heading
        self.L = .138
        self.h = .13
        self.time = 0.
        self.min_clear = np.inf

    def horn_pos(self):
        x, y, th = self.pose
        return np.array([x+self.h*math.cos(th), y+self.h*math.sin(th)])

    def place(self, r0, beta0_deg):
        """Horn pivot r0 from the speaker, speaker at beta0 (+ left) from the rover heading."""
        th = self.rng.uniform(-.3, .3)
        b = th+math.radians(beta0_deg)
        hp = self.speaker-r0*np.array([math.cos(b), math.sin(b)])
        self.pose = np.array([hp[0]-self.h*math.cos(th), hp[1]-self.h*math.sin(th), th])

    def amplitude(self, phi_deg):
        hp = self.horn_pos()
        th = self.pose[2]
        horn_dir = th+math.radians(phi_deg+self.horn_offset)

        def G(src):
            d = src-hp
            ang = math.atan2(d[1], d[0])-horn_dir
            ang = (ang+math.pi) % (2*math.pi)-math.pi
            return .3+.7*math.exp(-ang**2/(2*math.radians(77)**2)), max(np.hypot(*d), .03), math.atan2(-d[1], -d[0])

        g, r, out_ang = G(self.speaker)
        off = (out_ang-self.spk_axis+math.pi) % (2*math.pi)-math.pi
        directivity = .55+.45*math.cos(off) if abs(off) < math.pi/2 else .55*(1-abs(off)/math.pi)+.2
        power = (self.K*g*directivity/r)**2
        for p, coef in self.images:
            gi, ri, _ = G(p)
            power += (coef*self.K*gi*.8/ri)**2
        power += self.R**2*(.5+.5*g)   # diffuse field, slightly directional through the horn
        lnfield = sum(.04*math.sin(k@hp+ph) for k, ph in self.field)
        return math.sqrt(power)*math.exp(lnfield+self.rng.normal(0, .045))

    def clearance(self):
        x, y, th = self.pose
        c, s = math.cos(th), math.sin(th)
        front = self.L+BUMPER
        pts = [np.array([x+front*c-dy*s, y+front*s+dy*c]) for dy in (-HALF_WIDTH, 0, HALF_WIDTH)]
        return min(np.hypot(*(p-self.speaker)) for p in pts)-SPEAKER_R


class FakeEsp:
    simulated = True

    def __init__(self, world):
        self.w = world
        self.center, self.delta = 0., 1.
        self.pending = []          # the pair in flight was started with the previous settings
        self.plus_first = False
        self.seq = 0

    def flush(self):
        pass

    def set(self, center=None, delta=None):
        if delta is not None:
            self.delta = float(np.clip(delta, 1, 60))
        if center is not None:
            self.center = float(np.clip(center, -80+self.delta, 70-self.delta))

    def _pair(self, c, d):
        pm, pp = round(c-d), round(c+d)
        am, ap = self.w.amplitude(pm), self.w.amplitude(pp)
        ppm, ppp = int(min(4095, 25*am)), int(min(4095, 25*ap))
        clip = max(ppm, ppp) >= 4000 or self.w.rng.random() < .02
        flags = 2 if clip else 1
        self.seq += 1
        return {'seq': self.seq, 'phi_m': float(pm), 'phi_p': float(pp), 'Am': am, 'Ap': ap, 'Nm': 1., 'Np': 1.,
                'pp_m': ppm, 'pp_p': ppp, 'flags': flags}

    def read_pair(self, timeout=2.5):
        if not self.pending:
            self.pending.append((self.center, self.delta))
        c, d = self.pending.pop(0)
        out = self._pair(c, d)
        self.pending.append((self.center, self.delta))   # next pair starts with the settings now
        self.w.time += PAIR_S
        return out


class FakeCar:
    def __init__(self, world, cfg, rng):
        self.w, self.cfg, self.rng = world, cfg, rng
        self.dscale = rng.uniform(.6, .95)
        self.sscale = rng.uniform(.8, 1.05)
        self.sbias = rng.uniform(-3, 1)

    def move(self, distance, steer_deg, reverse=False):
        fwd, rev = .12, .12
        actual = distance*self.dscale*self.rng.uniform(.9, 1.1)*(-1 if reverse else 1)
        cmd = steer_deg+getattr(self, 'trim', 0.)
        delta = math.radians(np.clip(cmd*self.sscale+self.sbias, -40, 40))
        n = max(2, int(abs(actual)/.01))
        for _ in range(n):
            x, y, th = self.w.pose
            ds = actual/n
            self.w.pose = np.array([x+ds*math.cos(th), y+ds*math.sin(th), th+ds*math.tan(delta)/self.w.L])
            self.w.min_clear = min(self.w.min_clear, self.w.clearance())
        self.w.time += abs(distance)/fwd+.7
        return abs(distance)/fwd


def calibrate(world, cfg, d_stop, d_far):
    """Run calib-zero, calib-stop and calib-far as an operator would, in the simulated room."""
    esp = FakeEsp(world)
    cfg = dict(cfg)

    def scans(n, r, zero):
        world.place(r, 0.)
        world.pose[2] = 0.
        hp = world.speaker-np.array([r, 0.])
        world.pose[:2] = hp-np.array([world.h, 0.])
        out = []
        c = dict(cfg, horn_zero_deg=zero)
        for i in range(n):
            caps, st = demo.scan(esp, c, reverse=bool(i % 2))
            s = demo.analyze(caps, c, st)
            if s['ok']:
                out.append(s)
        return out

    res = scans(5, d_stop, 0.)      # calib-stop: speaker dead ahead at the stop distance sets zero and A_stop
    cfg['horn_zero_deg'] = float(np.median([s['beta_scan'] for s in res]))
    a_stop = float(np.median([s['A'] for s in res]))
    a_far = float(np.median([s['A'] for s in scans(4, d_far, cfg['horn_zero_deg'])]))
    cfg.update(A_stop=a_stop, d_stop_m=d_stop, A_far=a_far, d_far_m=d_far,
               range_exponent=float(np.clip(math.log(a_stop/a_far)/math.log(d_far/d_stop), .3, 2.)))
    return cfg


def trial(seed, a, base_cfg):
    rng = np.random.default_rng(seed)
    world = World(rng, volume=a.volume, room=not a.no_room, horn_offset=a.horn_offset)
    cfg = calibrate(world, dict(base_cfg, speed_fwd_mps=.12, speed_rev_mps=.12), a.d_stop, 1.0)
    world.min_clear = np.inf
    r0 = rng.uniform(a.r_min, a.r_max)
    b0 = rng.uniform(-a.beta_max, a.beta_max)
    world.place(r0, b0)
    if a.aim is not None:   # operator points the speaker at the rover's start, within +-aim deg
        hp = world.horn_pos()
        d = hp-world.speaker
        world.spk_axis = math.atan2(d[1], d[0])+math.radians(rng.uniform(-a.aim, a.aim))
    world.time = 0.
    esp, car = FakeEsp(world), FakeCar(world, cfg, rng)
    if a.slip is not None:
        car.dscale = a.slip
    if getattr(a, 'steer_bias', None) is not None:
        car.sbias = a.steer_bias
    if getattr(a, 'steer_scale', None) is not None:
        car.sscale = a.steer_scale
    car.trim = cfg.get('steer_trim_deg', 0.)
    lines = []
    res = demo.run_demo(esp, car, cfg, say=lines.append)
    hp = world.horn_pos()
    d = world.speaker-hp
    final_r = float(np.hypot(*d))
    final_b = math.degrees((math.atan2(d[1], d[0])-world.pose[2]+math.pi) % (2*math.pi)-math.pi)
    return {'seed': seed, 'r0': r0, 'b0': b0, 'outcome': res['outcome'], 'cycles': res['cycles'],
            'final_r': final_r, 'final_b': final_b, 'min_clear': world.min_clear, 'time': world.time,
            'n': cfg['range_exponent'], 'zero_err': cfg['horn_zero_deg']+world.horn_offset, 'log': lines}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--trials', type=int, default=200)
    p.add_argument('--seed', type=int, default=7000)
    p.add_argument('--d-stop', type=float, default=.30)
    p.add_argument('--r-min', type=float, default=1.2); p.add_argument('--r-max', type=float, default=2.0)
    p.add_argument('--beta-max', type=float, default=50.)
    p.add_argument('--volume', type=float, default=.6)
    p.add_argument('--no-room', action='store_true')
    p.add_argument('--horn-offset', type=float, default=None, help='fixed horn mount error (deg); default U(-15, 15)')
    p.add_argument('--slip', type=float, default=None, help='floor/commanded travel ratio; default U(0.6, 0.95)')
    p.add_argument('--steer-bias', type=float, default=None, help='wheel angle error at "straight" (deg, - = right)')
    p.add_argument('--steer-scale', type=float, default=None, help='actual/commanded wheel angle (wide turns < 1)')
    p.add_argument('--set', action='append', default=[], help='demo setting key=value (float)')
    p.add_argument('--aim', type=float, default=None,
                   help='speaker aimed at the rover start within +-AIM deg (default: speaker fixed facing -x)')
    p.add_argument('--show', type=int, default=0, help='print the console log of the first N trials')
    a = p.parse_args()
    cfg = dict(demo.DEFAULTS, wheelbase_m=.138)
    for kv in a.set:
        k, v = kv.split('=')
        cfg[k] = float(v)
    rows = [trial(a.seed+i, a, cfg) for i in range(a.trials)]
    for r in rows[:a.show]:
        print(f"--- seed {r['seed']}: start {r['r0']:.2f} m at {r['b0']:+.0f} deg")
        print('\n'.join(r['log']))
        print(f"final {r['final_r']:.2f} m, {r['final_b']:+.0f} deg, min clearance {r['min_clear']:.2f} m, {r['time']:.0f} s")
    arr = [r for r in rows if r['outcome'] == 'arrived']
    fr = np.array([r['final_r'] for r in rows])
    fb = np.abs([r['final_b'] for r in rows])
    contact = sum(r['min_clear'] <= 0 for r in rows)
    good = sum(r['outcome'] == 'arrived' and abs(r['final_r']-a.d_stop) <= .12 and abs(r['final_b']) <= 25
               and r['min_clear'] > 0 for r in rows)
    print(f'trials {len(rows)}: arrived {len(arr)}, contact {contact}, '
          f'success (arrived, |r - d_stop| <= 0.12 m, |bearing| <= 25 deg, no contact) {good}')
    print(f'final range m: median {np.median(fr):.3f}, 5-95 % {np.percentile(fr, 5):.3f}-{np.percentile(fr, 95):.3f}')
    print(f'final |bearing| deg: median {np.median(fb):.1f}, 95 % {np.percentile(fb, 95):.1f}')
    print(f"cycles median {np.median([r['cycles'] for r in rows]):.0f}, time median {np.median([r['time'] for r in rows]):.0f} s, "
          f"95 % {np.percentile([r['time'] for r in rows], 95):.0f} s")
    print(f"calib: n median {np.median([r['n'] for r in rows]):.2f}, horn-zero error sd {np.std([r['zero_err'] for r in rows]):.1f} deg")
    outcomes = {}
    for r in rows:
        outcomes[r['outcome']] = outcomes.get(r['outcome'], 0)+1
    print('outcomes', outcomes)
    bad = [r for r in rows if not (r['outcome'] == 'arrived' and abs(r['final_r']-a.d_stop) <= .12 and abs(r['final_b']) <= 25 and r['min_clear'] > 0)]
    for r in bad[:8]:
        print(f"  fail seed {r['seed']}: start {r['r0']:.2f}/{r['b0']:+.0f}, {r['outcome']}, final {r['final_r']:.2f} m {r['final_b']:+.0f} deg, clear {r['min_clear']:.2f}")


if __name__ == '__main__':
    main()
