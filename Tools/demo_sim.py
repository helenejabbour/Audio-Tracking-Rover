#!/usr/bin/env python3
"""Monte Carlo check of rover.demo (stop-listen-turn-drive, --speedy, --follow) against a room model.

The ESP32 and car are replaced by stand-ins with the same methods, sharing one world clock.
Acoustics are incoherent (multi-tone power average): direct path with speaker directivity, first-order
wall images, a diffuse floor, horn pattern 0.3 + 0.7 Gaussian (sigma 77 deg), a smooth position-dependent
level field and per-capture noise. Capture timing follows the firmware: settle + 38 ms + slew at 300 deg/s,
and the rover keeps moving during captures when it is driving. The car has odometry scale, steering scale
and steering bias errors. A target (rover2) can drive a slow open-loop profile with the speaker on its back.

  python3 Tools/demo_sim.py --trials 200 --aim 25
  python3 Tools/demo_sim.py --trials 200 --aim 25 --speedy
  python3 Tools/demo_sim.py --trials 50 --follow --speedy --target stopgo
  python3 Tools/demo_sim.py --trials 50 --follow --cruise --target straight
"""
import argparse
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from rover import demo  # noqa: E402

SPEAKER_R = .05       # speaker body radius (m)
BUMPER = .09          # front overhang ahead of the front axle
HALF_WIDTH = .08
SLEW_DPS = 300.
CAPTURE_S = .038


class World:
    def __init__(self, rng, volume=.6, horn_offset=None, room=True, big=False, reflect=1., horn_sigma=77., horn_floor=.3,
                 lobes=0., rev_lobes=0.):
        self.rng = rng
        self.horn_sigma, self.horn_floor = horn_sigma, horn_floor
        self.K, self.R = 57.4*volume, 22.*volume
        self.horn_offset = rng.uniform(-15, 15) if horn_offset is None else horn_offset
        self.speaker = np.array([0., 0.])
        self.spk_axis = math.pi
        walls = [('x', 3.5), ('x', -3.5), ('y', 3.3), ('y', -3.6)] if big else [('x', .7), ('x', -2.6), ('y', 1.7), ('y', -1.9)]
        self.walls = walls if room else []
        self.wall_coef = [min(.95, rng.uniform(.35, .6)*reflect) for _ in self.walls]
        self.field = [(rng.normal(size=2)*2*math.pi/rng.uniform(.25, .6), rng.uniform(0, 2*math.pi)) for _ in range(4)]
        # --lobes: frozen multipath lobes over the horn's world direction, felt only when the chassis is NOT
        # pointed at the speaker (the hardware observation: on-axis bearings are right, off-axis ones are not)
        self.lobes = lobes
        # --rev-lobes: reverberant-field fluctuation over horn direction, frozen per 15 cm cell (changes only when
        # the rover moves), weighted by the reverberant share of the power: negligible close, dominant past ~2.5 m
        self.rev_lobes, self.rev_cells, self.rev_seed = rev_lobes, {}, int(rng.integers(1 << 30))
        self.lobe_terms = [(rng.uniform(2.5, 7.), rng.uniform(0, 2*math.pi)) for _ in range(3)]
        self.pose = np.array([0., 0., 0.])
        self.L, self.h = .138, .13
        self.time = 0.
        self.min_clear = np.inf
        self.car = None
        self.target = None

    # geometry
    def horn_pos(self):
        x, y, th = self.pose
        return np.array([x+self.h*math.cos(th), y+self.h*math.sin(th)])

    def place(self, r0, beta0_deg):
        th = self.rng.uniform(-.3, .3)
        b = th+math.radians(beta0_deg)
        hp = self.speaker-r0*np.array([math.cos(b), math.sin(b)])
        self.pose = np.array([hp[0]-self.h*math.cos(th), hp[1]-self.h*math.sin(th), th])

    def range_bearing(self):
        d = self.speaker-self.horn_pos()
        b = math.degrees((math.atan2(d[1], d[0])-self.pose[2]+math.pi) % (2*math.pi)-math.pi)
        return float(np.hypot(*d)), b

    def clearance(self):
        x, y, th = self.pose
        c, s = math.cos(th), math.sin(th)
        front = self.L+BUMPER
        pts = [np.array([x+front*c-dy*s, y+front*s+dy*c]) for dy in (-HALF_WIDTH, 0, HALF_WIDTH)]
        return min(np.hypot(*(p-self.speaker)) for p in pts)-SPEAKER_R

    # time
    def advance(self, dt):
        n = max(1, int(math.ceil(dt/.02)))
        for _ in range(n):
            h = dt/n
            if self.car is not None:
                self.car.integrate(h)
            if self.target is not None:
                self.target.integrate(h)
            self.time += h
            self.min_clear = min(self.min_clear, self.clearance())

    # acoustics
    def images(self):
        out = []
        for (axis, c), coef in zip(self.walls, self.wall_coef):
            p = self.speaker.copy()
            if axis == 'x':
                p[0] = 2*c-p[0]
            else:
                p[1] = 2*c-p[1]
            out.append((p, coef))
        return out

    def amplitude(self, phi_deg):
        hp = self.horn_pos()
        horn_dir = self.pose[2]+math.radians(phi_deg+self.horn_offset)

        def G(src):
            d = src-hp
            ang = (math.atan2(d[1], d[0])-horn_dir+math.pi) % (2*math.pi)-math.pi
            f = self.horn_floor
            return f+(1-f)*math.exp(-ang**2/(2*math.radians(self.horn_sigma)**2)), max(np.hypot(*d), .03), math.atan2(-d[1], -d[0])

        g, r, out_ang = G(self.speaker)
        off = (out_ang-self.spk_axis+math.pi) % (2*math.pi)-math.pi
        directivity = .55+.45*math.cos(off) if abs(off) < math.pi/2 else .55*(1-abs(off)/math.pi)+.2
        power = (self.K*g*directivity/r)**2
        for p, coef in self.images():
            gi, ri, _ = G(p)
            power += (coef*self.K*gi*.8/ri)**2
        power += self.R**2*(.5+.5*g)
        lnfield = sum(.04*math.sin(k@hp+ph) for k, ph in self.field)
        if self.rev_lobes:
            cell = (int(math.floor(hp[0]/.15)), int(math.floor(hp[1]/.15)))
            if cell not in self.rev_cells:
                r_ = np.random.default_rng([self.rev_seed, cell[0] & 0xffff, cell[1] & 0xffff])
                self.rev_cells[cell] = [(r_.uniform(1.5, 4.), r_.uniform(0, 2*math.pi)) for _ in range(3)]
            rev_share = self.R**2*(.5+.5*g)/power
            lnfield += self.rev_lobes*rev_share*sum(math.sin(k*horn_dir+ph) for k, ph in self.rev_cells[cell])/math.sqrt(1.5)
        if self.lobes:
            _, b_true = self.range_bearing()
            w = 1-math.exp(-(b_true/25.)**2)
            lnfield += self.lobes*w*sum(math.sin(k*horn_dir+ph) for k, ph in self.lobe_terms)/math.sqrt(1.5)
        return math.sqrt(power)*math.exp(lnfield+self.rng.normal(0, .045))


class Target:
    """rover2: open-loop profile, speaker on its back facing the follower."""

    def __init__(self, world, kind, speed, heading, move_s=1.5, pause_s=2.5, start_after=0.):
        self.w, self.kind, self.v, self.heading = world, kind, speed, heading
        self.move_s, self.pause_s, self.start_after = move_s, pause_s, start_after
        self.t = 0.

    def integrate(self, h):
        self.t += h
        t = self.t-self.start_after
        if t < 0:
            return
        if self.kind == 'stopgo' and (t % (self.move_s+self.pause_s)) >= self.move_s:
            return
        if self.kind == 'arc':
            self.heading += h*self.v/1.2
        elif self.kind == 'zigzag':
            self.heading += h*.25*math.cos(2*math.pi*t/12.)
        self.w.speaker = self.w.speaker+h*self.v*np.array([math.cos(self.heading), math.sin(self.heading)])
        self.w.spk_axis = self.heading+math.pi


class FakeEsp:
    simulated = True

    def __init__(self, world, settle_ms=300):
        self.w = world
        self.center, self.delta, self.settle = 0., 1., settle_ms/1000.
        self.pending = []
        self.angle = 0.
        self.seq = 0

    def flush(self):
        pass

    def send(self, text):
        if text.startswith('S'):
            self.settle = float(text[1:])/1000.

    def set_settle(self, ms):
        self.settle = ms/1000.

    def set(self, center=None, delta=None):
        if delta is not None:
            self.delta = float(np.clip(delta, 1, 60))
        if center is not None:
            self.center = float(np.clip(center, -80+self.delta, 70-self.delta))

    def _capture(self, phi):
        self.w.advance(abs(phi-self.angle)/SLEW_DPS+self.settle+CAPTURE_S)
        self.angle = phi
        return self.w.amplitude(phi)

    def read_pair(self, timeout=2.5):
        if not self.pending:
            self.pending.append((self.center, self.delta))
        c, d = self.pending.pop(0)
        self.pending.append((self.center, self.delta))
        pm, pp = round(c-d), round(c+d)
        order = [(pp, 'p'), (pm, 'm')] if self.seq % 2 else [(pm, 'm'), (pp, 'p')]
        amps = {}
        for phi, key in order:
            amps[key] = self._capture(phi)
        ppm, ppp = int(min(4095, 25*amps['m'])), int(min(4095, 25*amps['p']))
        clip = max(ppm, ppp) >= 4000 or self.w.rng.random() < .02
        self.seq += 1
        return {'seq': self.seq, 'phi_m': float(pm), 'phi_p': float(pp), 'Am': amps['m'], 'Ap': amps['p'],
                'Nm': 1., 'Np': 1., 'pp_m': ppm, 'pp_p': ppp, 'flags': 2 if clip else 1}


class FakeCar:
    """Car with odometry/steering errors. move() blocks (advancing the world); go()/stop() are continuous."""

    def __init__(self, world, cfg, rng, base):
        self.w, self.cfg, self.rng, self.base = world, cfg, rng, base
        self.dscale = rng.uniform(.6, .95)
        self.sscale = rng.uniform(.8, 1.05)
        self.sbias = rng.uniform(-3, 1)
        self.trim = cfg.get('steer_trim_deg', 0.)
        self.v, self.delta = 0., 0.
        self.dry = False
        world.car = self

    def wheel(self, steer_deg):
        return math.radians(np.clip((steer_deg+self.trim)*self.sscale+self.sbias, -40, 40))

    def true_speed(self, pwm):
        return demo.table_speed(self.base, pwm)*self.dscale

    def speed_at(self, pwm):
        fwd, _ = demo.drive_speeds(self.cfg, self.base)
        return fwd*demo.table_speed(self.base, pwm)/demo.table_speed(self.base, self.cfg['drive_pwm'])

    def integrate(self, h):
        if self.v == 0.:
            return
        x, y, th = self.w.pose
        ds = self.v*h
        self.w.pose = np.array([x+ds*math.cos(th), y+ds*math.sin(th), th+ds*math.tan(self.delta)/self.w.L])

    def go(self, steer_deg, pwm, preload=False):
        self.delta = self.wheel(steer_deg)
        self.v = self.true_speed(pwm)

    def stop(self):
        self.v = 0.

    def move(self, distance, steer_deg, reverse=False):
        fwd, rev = demo.drive_speeds(self.cfg, self.base)
        seconds = abs(distance)/(rev if reverse else fwd)
        self.w.advance(self.cfg['servo_wait_s'])
        self.delta = self.wheel(steer_deg)
        self.v = self.true_speed(self.cfg['drive_pwm'])*self.rng.uniform(.9, 1.1)*(-1 if reverse else 1)
        self.w.advance(seconds)
        self.v = 0.
        self.w.advance(self.cfg['stop_wait_s'])
        return seconds


def calibrate(world, cfg, d_stop, d_far, settle_ms):
    esp = FakeEsp(world, settle_ms)
    cfg = dict(cfg)

    def scans(n, r, zero):
        hp = world.speaker-np.array([r, 0.])
        world.pose = np.array([hp[0]-world.h, hp[1], 0.])
        c = dict(cfg, horn_zero_deg=zero)
        out = []
        for i in range(n):
            caps, st = demo.scan(esp, c, reverse=bool(i % 2))
            s = demo.analyze(caps, c, st)
            if s['ok']:
                out.append(s)
        return out

    res = scans(5, d_stop, 0.)
    cfg['horn_zero_deg'] = float(np.median([s['beta_scan'] for s in res]))
    a_stop = float(np.median([s['A'] for s in res]))
    a_far = float(np.median([s['A'] for s in scans(4, d_far, cfg['horn_zero_deg'])]))
    cfg.update(A_stop=a_stop, d_stop_m=d_stop, A_far=a_far, d_far_m=d_far,
               range_exponent=float(np.clip(math.log(a_stop/a_far)/math.log(d_far/d_stop), .3, 2.)))
    return cfg


def make_cfg(a):
    cfg = dict(demo.DEFAULTS, wheelbase_m=.138, settle_ms=300, speed_fwd_mps=None, speed_rev_mps=None, steer_trim_deg=0.)
    for kv in a.set:
        k, v = kv.split('=')
        cfg[k] = float(v)
    return cfg


def trial(seed, a, base_cfg):
    rng = np.random.default_rng(seed)
    base = demo.load_base()
    world = World(rng, volume=a.volume, room=not a.no_room, horn_offset=a.horn_offset, big=a.follow and not a.small_room,
                  reflect=a.reflect, horn_sigma=a.horn_sigma, horn_floor=a.horn_floor, lobes=a.lobes,
                  rev_lobes=a.rev_lobes)
    if a.corridor:
        # demo-room layout: target drives straight down +x, side walls at y = +-W/2, end wall just past its stop
        x_end = a.target_speed*a.follow_s+.5
        world.walls = [('y', a.corridor/2), ('y', -a.corridor/2), ('x', x_end), ('x', -(a.r_max+.8))]
        world.wall_coef = [min(1.4, rng.uniform(.35, .6)*a.reflect) for _ in world.walls]
        if a.one_wall:                                   # only the +y wall is hard; the rest absorb
            world.wall_coef = [world.wall_coef[0], .1, .2, .2]
    cfg = calibrate(world, base_cfg, a.d_stop, 1.0, base_cfg['settle_ms'])
    car = FakeCar(world, cfg, rng, base)
    if a.slip is not None:
        car.dscale = a.slip
    if a.steer_bias is not None:
        car.sbias = a.steer_bias
    if a.steer_scale is not None:
        car.sscale = a.steer_scale
    # the operator measured the floor speed with drive-test
    cfg['speed_fwd_mps'] = cfg['speed_rev_mps'] = car.true_speed(cfg['drive_pwm'])
    if a.trimmed:                     # ... and the wheel pull (drive-test sideways offset), to +-0.5 deg
        car.trim = -car.sbias/car.sscale+rng.uniform(-.5, .5)
    world.min_clear = np.inf
    world.speaker = np.array([0., 0.])
    world.place(rng.uniform(a.r_min, a.r_max), rng.uniform(-a.beta_max, a.beta_max))
    if a.corridor:
        r0, y0, b0 = rng.uniform(a.r_min, a.r_max), rng.uniform(-.15, .15), math.radians(rng.uniform(-a.beta_max, a.beta_max))
        hp = np.array([-math.sqrt(r0*r0-y0*y0), y0])
        th = math.atan2(-y0, -hp[0])-b0
        world.pose = np.array([hp[0]-world.h*math.cos(th), hp[1]-world.h*math.sin(th), th])
    if a.aim is not None:
        d = world.horn_pos()-world.speaker
        world.spk_axis = math.atan2(d[1], d[0])+math.radians(rng.uniform(-a.aim, a.aim))
    world.time = 0.
    esp = FakeEsp(world, cfg['settle_ms'])
    lines = []
    if a.follow:
        trace = []
        d = world.speaker-world.horn_pos()
        away = 0. if a.corridor else math.atan2(d[1], d[0])+math.radians(rng.uniform(-20, 20))
        world.target = Target(world, a.target, a.target_speed, away, start_after=a.target_delay)
        world.spk_axis = away+math.pi

        if a.after_arrival:
            world.target.start_after = 1e9

        def say(t):
            if a.after_arrival and ('ARRIVED' in t or 'close behind' in t) and world.target.start_after > 1e8:
                world.target.start_after = world.target.t+3.
                t += '   [rover2 starts in 3 s]'
            lines.append(f'{world.time:6.1f}s {t}')
            trace.append((world.time, *world.range_bearing()))
            if world.time > a.follow_s:
                raise TimeoutError
        try:
            demo.run_demo(esp, car, cfg, follow=True, speedy=a.speedy, cruise=a.cruise, say=say, max_cycles=400)
        except TimeoutError:
            pass
        car.stop()
        t_go = world.target.start_after if a.after_arrival else a.target_delay
        tr = np.array([(t, r) for t, r, _ in trace if t > t_go+20])
        final_r, final_b = world.range_bearing()
        tb = np.array([abs(b) for t, _, b in trace if t > t_go+10])
        return {'seed': seed, 'outcome': 'follow', 'min_clear': world.min_clear, 'time': world.time,
                'aligned': float(np.mean(tb < 20.)) if len(tb) else np.nan,
                'r_med': float(np.median(tr[:, 1])) if len(tr) else np.nan,
                'r_max': float(tr[:, 1].max()) if len(tr) else np.nan,
                'final_r': final_r, 'final_b': final_b,
                'target_moved': float(np.hypot(*world.speaker)), 'log': lines,
                'cycles': 0, 'n': cfg['range_exponent'], 'zero_err': cfg['horn_zero_deg']+world.horn_offset}
    res = demo.run_demo(esp, car, cfg, speedy=a.speedy, continuous=a.continuous,
                        say=lambda t: lines.append(f'{world.time:6.1f}s {t}'), max_cycles=60 if a.continuous else None)
    final_r, final_b = world.range_bearing()
    return {'seed': seed, 'outcome': res['outcome'], 'cycles': res['cycles'],
            'final_r': final_r, 'final_b': final_b, 'min_clear': world.min_clear, 'time': world.time,
            'n': cfg['range_exponent'], 'zero_err': cfg['horn_zero_deg']+world.horn_offset, 'log': lines}


def parser():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--trials', type=int, default=200)
    p.add_argument('--seed', type=int, default=7000)
    p.add_argument('--d-stop', type=float, default=.30)
    p.add_argument('--r-min', type=float, default=1.2); p.add_argument('--r-max', type=float, default=2.0)
    p.add_argument('--beta-max', type=float, default=50.)
    p.add_argument('--volume', type=float, default=.6)
    p.add_argument('--no-room', action='store_true')
    p.add_argument('--reflect', type=float, default=1., help='wall reflection coefficient scale (1.6 ~ hard walls)')
    p.add_argument('--small-room', action='store_true', help='follow mode in the small room (walls 0.7-2.6 m)')
    p.add_argument('--horn-sigma', type=float, default=77.); p.add_argument('--horn-floor', type=float, default=.3)
    p.add_argument('--lobes', type=float, default=0., help='off-axis multipath lobe depth (ln units, 0.3 = strong)')
    p.add_argument('--rev-lobes', type=float, default=0., help='reverberant-field lobe depth (ln units), frozen per spot')
    p.add_argument('--one-wall', action='store_true', help='corridor: only one side wall reflects')
    p.add_argument('--corridor', type=float, default=0., help='follow: room W m wide around the straight target path')
    p.add_argument('--aim', type=float, default=None,
                   help='speaker aimed at the rover start within +-AIM deg (default: speaker fixed facing -x)')
    p.add_argument('--horn-offset', type=float, default=None, help='fixed horn mount error (deg); default U(-15, 15)')
    p.add_argument('--slip', type=float, default=None, help='floor/table speed ratio; default U(0.6, 0.95)')
    p.add_argument('--steer-bias', type=float, default=None, help='wheel angle error at "straight" (deg, - = right)')
    p.add_argument('--steer-scale', type=float, default=None, help='actual/commanded wheel angle (wide turns < 1)')
    p.add_argument('--set', action='append', default=[], help='demo setting key=value (float)')
    p.add_argument('--speedy', action='store_true')
    p.add_argument('--trimmed', action='store_true', help='steering trim measured with drive-test (residual +-0.5 deg)')
    p.add_argument('--continuous', action='store_true', help='run --continuous: approach without stop-to-sweep')
    p.add_argument('--cruise', action='store_true', help='with --follow: sweep while creeping, never stop to sweep')
    p.add_argument('--follow', action='store_true', help='moving target (rover2) instead of a fixed beacon')
    p.add_argument('--target', default='stopgo', choices=['straight', 'stopgo', 'arc', 'zigzag'])
    p.add_argument('--target-speed', type=float, default=.04, help='rover2 floor speed while moving (m/s)')
    p.add_argument('--target-delay', type=float, default=0., help='rover2 starts this many s after the follower')
    p.add_argument('--follow-s', type=float, default=150.)
    p.add_argument('--after-arrival', action='store_true', help='rover2 starts 3 s after the first ARRIVED')
    p.add_argument('--show', type=int, default=0, help='print the console log of the first N trials')
    return p


def main():
    a = parser().parse_args()
    cfg = make_cfg(a)
    rows = [trial(a.seed+i, a, cfg) for i in range(a.trials)]
    for r in rows[:a.show]:
        print(f"--- seed {r['seed']}")
        print('\n'.join(r['log']))
        print(f"final {r['final_r']:.2f} m, {r['final_b']:+.0f} deg, min clearance {r['min_clear']:.2f} m, {r['time']:.0f} s")
    contact = sum(r['min_clear'] <= 0 for r in rows)
    if a.follow:
        rm = np.array([r['r_med'] for r in rows]); rx = np.array([r['r_max'] for r in rows])
        print(f"follow trials {len(rows)} ({a.target}, {a.target_speed:.2f} m/s, {a.follow_s:.0f} s): contact {contact}, "
              f"target moved median {np.median([r['target_moved'] for r in rows]):.2f} m")
        print(f"range from 20 s after rover2 starts: median {np.nanmedian(rm):.2f} m, worst max {np.nanmax(rx):.2f} m, "
              f"trials that never fell behind 1.0 m: {int(np.sum(rx < 1.0))}/{len(rows)}")
        print(f"final range median {np.median([r['final_r'] for r in rows]):.2f} m, final |bearing| median "
              f"{np.median(np.abs([r['final_b'] for r in rows])):.0f} deg, time pointed within 20 deg (from 10 s): "
              f"median {100*np.nanmedian([r['aligned'] for r in rows]):.0f} %, worst {100*np.nanmin([r['aligned'] for r in rows]):.0f} %, "
              f"lost (< 50 %) {sum(r['aligned'] < .5 for r in rows)}/{len(rows)}")
        return
    fr = np.array([r['final_r'] for r in rows]); fb = np.abs([r['final_b'] for r in rows])
    good = sum(r['outcome'] == 'arrived' and abs(r['final_r']-a.d_stop) <= .12 and abs(r['final_b']) <= 25
               and r['min_clear'] > 0 for r in rows)
    arrived = sum(r['outcome'] == 'arrived' for r in rows)
    print(f'trials {len(rows)}: arrived {arrived}, contact {contact}, '
          f'success (arrived, |r - d_stop| <= 0.12 m, |bearing| <= 25 deg, no contact) {good}')
    print(f'final range m: median {np.median(fr):.3f}, 5-95 % {np.percentile(fr, 5):.3f}-{np.percentile(fr, 95):.3f}')
    print(f'final |bearing| deg: median {np.median(fb):.1f}, 95 % {np.percentile(fb, 95):.1f}')
    print(f"cycles median {np.median([r['cycles'] for r in rows]):.0f}, time median {np.median([r['time'] for r in rows]):.0f} s, "
          f"95 % {np.percentile([r['time'] for r in rows], 95):.0f} s")
    outcomes = {}
    for r in rows:
        outcomes[r['outcome']] = outcomes.get(r['outcome'], 0)+1
    print('outcomes', outcomes)
    bad = [r for r in rows if not (r['outcome'] == 'arrived' and abs(r['final_r']-a.d_stop) <= .12
                                   and abs(r['final_b']) <= 25 and r['min_clear'] > 0)]
    for r in bad[:6]:
        print(f"  fail seed {r['seed']}: {r['outcome']}, final {r['final_r']:.2f} m {r['final_b']:+.0f} deg, clear {r['min_clear']:.2f}")


if __name__ == '__main__':
    main()
