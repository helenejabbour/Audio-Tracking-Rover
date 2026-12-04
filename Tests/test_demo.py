"""Tests for rover.demo (stop-listen-turn-drive demo mode). No hardware needed."""
import math
import os
import sys
import types
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from rover import demo  # noqa: E402
from rover.sensing import encode_v2  # noqa: E402


def gaussian_caps(beta, A0=50., sigma=77., zero=0., noise=0., rng=None, angles=range(-60, 61, 20), reps=4):
    caps = []
    for ang in angles:
        for _ in range(reps):
            g = .3+.7*math.exp(-((ang-zero)-beta)**2/(2*sigma**2))
            caps.append((float(ang), A0*g*(math.exp(rng.normal(0, noise)) if rng is not None else 1.)))
    return caps


class FirmwareSerial:
    """Byte-level stand-in for esp32_acoustic_v2: a pair starts with the P/D values current when the
    previous pair finished (the one in flight ignores later commands); D is applied before P clamps."""

    def __init__(self, amplitude):
        self.amplitude = amplitude
        self.center, self.delta, self.seq, self.out = 0., 50., 0, b''
        self.next_pair = (0., 50.)
        self.commands = []
        self.timeout = .05

    def write(self, data):
        for line in data.decode().split('\n'):
            line = line.strip()
            if not line:
                continue
            self.commands.append(line)
            v = float(line[1:])
            if line[0] == 'D':
                self.delta = min(max(v, 1.), 60.)
                self.center = min(max(self.center, -80+self.delta), 70-self.delta)
            elif line[0] == 'P':
                self.center = min(max(v, -80+self.delta), 70-self.delta)

    @property
    def in_waiting(self):
        if not self.out:
            c, d = self.next_pair
            self.next_pair = (self.center, self.delta)
            pm, pp = round(c-d), round(c+d)
            am, ap = self.amplitude(pm), self.amplitude(pp)
            fields = [self.seq, 1000*self.seq, 1000*self.seq+150, 1000*self.seq+300, f'{pm:.1f}', f'{pp:.1f}',
                      f'{am:.4f}', f'{ap:.4f}', '1.0000', '1.0000', 900, 900, 1 | (8 if self.seq % 2 else 0)]
            self.seq += 1
            self.out += ('B2,ignored\n'+encode_v2(fields)+'\n').encode()
        return len(self.out)

    def reset_input_buffer(self):
        self.out = b''

    def read(self, n=1):
        n = max(1, n)
        chunk, self.out = self.out[:n], self.out[n:]
        return chunk

    def close(self):
        pass


def fake_esp(amplitude):
    esp = object.__new__(demo.Esp)
    esp.ser = FirmwareSerial(amplitude)
    esp.buffer = b''
    return esp


class DemoTests(unittest.TestCase):
    def setUp(self):
        self.cfg = dict(demo.DEFAULTS, wheelbase_m=.138, A_stop=100., d_stop_m=.3, range_exponent=1.)

    def test_bearing_from_clean_sweep(self):
        for beta in (-40., -15., 0., 20., 45.):
            s = demo.analyze(gaussian_caps(beta), self.cfg)
            self.assertTrue(s['ok'])
            self.assertAlmostEqual(s['beta'], beta, delta=6.)
            self.assertFalse(s['edge'])

    def test_horn_zero_is_subtracted(self):
        cfg = dict(self.cfg, horn_zero_deg=-12.)
        s = demo.analyze(gaussian_caps(10., zero=-12.), cfg)
        self.assertAlmostEqual(s['beta'], 10., delta=6.)

    def test_beacon_past_edge_is_flagged(self):
        s = demo.analyze(gaussian_caps(110.), self.cfg)
        self.assertTrue(s['ok'] and s['edge'])
        self.assertGreater(s['beta'], 55.)

    def test_noisy_sweep_spread(self):
        rng = np.random.default_rng(1)
        b = [demo.analyze(gaussian_caps(25., noise=.045, rng=rng), self.cfg)['beta'] for _ in range(200)]
        self.assertLess(abs(np.mean(b)-25.), 4.)
        self.assertLess(np.std(b), 12.)

    def test_too_few_captures(self):
        self.assertFalse(demo.analyze([(0., 10.), (20., 11.)], self.cfg)['ok'])

    def test_scan_through_firmware_emulation(self):
        esp = fake_esp(lambda phi: 40.*(.3+.7*math.exp(-(phi-20.)**2/(2*77.**2))))
        caps, stats = demo.scan(esp, self.cfg)
        self.assertEqual(stats['pairs'], 12)
        self.assertEqual(len(caps), 24)
        self.assertEqual(sorted({round(p) for p, _ in caps}), list(range(-60, 61, 20)))
        self.assertEqual(esp.ser.commands[:2], ['D10', 'P-50'])
        s = demo.analyze(caps, self.cfg, stats)
        self.assertAlmostEqual(s['beta'], 20., delta=4.)
        caps2, stats2 = demo.scan(esp, self.cfg, reverse=True)   # ping-pong back
        self.assertEqual(stats2['pairs'], 12)

    def test_scan_shifts_with_horn_zero(self):
        cfg = dict(self.cfg, horn_zero_deg=-25.)
        esp = fake_esp(lambda phi: 40.)
        caps, _ = demo.scan(esp, cfg)
        angles = sorted({round(p) for p, _ in caps})
        self.assertGreaterEqual(min(angles), -80)
        self.assertLess(max(angles), 50)

    def test_decisions(self):
        far = {'ok': True, 'beta': 5., 'A': 30., 'clip_frac': 0., 'edge': False}
        a = demo.decide(far, self.cfg, {})
        self.assertEqual(a['kind'], 'drive')
        self.assertGreater(a['steer'], 0)
        self.assertLessEqual(a['dist'], self.cfg['max_step_m'])
        side = dict(far, beta=-50., A=20.)          # ~1.5 m: forward full-lock turn
        a = demo.decide(side, self.cfg, {})
        self.assertEqual((a['kind'], a['reverse']), ('turn', False))
        self.assertLess(a['steer'], 0)
        mid = dict(far, beta=-50., A=40.)           # ~0.75 m: reverse-turn (forward would orbit)
        a = demo.decide(mid, self.cfg, {})
        self.assertEqual((a['kind'], a['reverse']), ('turn', True))
        self.assertGreater(a['steer'], 0)
        state = {'last_act': {'kind': 'turn', 'reverse': False, 'turn_deg': -40.}, 'last_beta': -50.}
        a = demo.decide(dict(side, beta=-48.), self.cfg, state)   # forward turn did not help: orbit guard
        self.assertTrue(a['reverse'])
        a = demo.decide(dict(side, beta=48.), self.cfg, state)    # side flipped: overshoot, not orbit
        self.assertEqual((a['kind'], a['reverse']), ('turn', False))
        a = demo.decide(dict(far, beta=0., edge=True), self.cfg, {})
        self.assertLessEqual(abs(a['turn_deg']), self.cfg['edge_turn_deg'])   # edge: fixed modest turn
        close_side = dict(far, beta=40., A=80.)
        a = demo.decide(close_side, self.cfg, {})
        self.assertEqual((a['kind'], a['reverse']), ('turn', True))
        self.assertLess(a['steer'], 0)          # reverse with wheels right swings the nose left
        loud = dict(far, beta=8., A=95.)
        self.assertEqual(demo.decide(loud, self.cfg, {})['kind'], 'arrive')
        clipped = dict(far, A=60., clip_frac=.5)
        self.assertEqual(demo.decide(clipped, self.cfg, {})['kind'], 'arrive')

    def sim(self, argv, n, seed=9000):
        sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'Tools'))
        import demo_sim
        a = demo_sim.parser().parse_args(argv)
        cfg = demo_sim.make_cfg(a)
        return [demo_sim.trial(seed+i, a, cfg) for i in range(n)]

    def ok(self, r):
        return (r['outcome'] == 'arrived' and abs(r['final_r']-.3) <= .12 and abs(r['final_b']) <= 25
                and r['min_clear'] > 0)

    def test_simulated_room_success_rate(self):
        rows = self.sim(['--aim', '25', '--set', 'far_straight=0'], 20)
        self.assertGreaterEqual(sum(map(self.ok, rows)), 19)

    def test_speedy_success_rate(self):
        rows = self.sim(['--aim', '25', '--speedy'], 20)
        self.assertGreaterEqual(sum(map(self.ok, rows)), 18)
        self.assertEqual(sum(r['min_clear'] <= 0 for r in rows), 0)

    def test_speedy_follow_keeps_up(self):
        rows = self.sim(['--aim', '20', '--follow', '--speedy', '--after-arrival', '--target', 'stopgo',
                         '--target-speed', '0.05', '--follow-s', '160'], 4)
        self.assertEqual(sum(r['min_clear'] <= 0 for r in rows), 0)
        self.assertTrue(all(r['r_max'] < 1.2 for r in rows))
        self.assertTrue(all(r['target_moved'] > 1.0 for r in rows))

    def test_far_keeps_heading_and_clip_needs_loudness(self):
        far = {'ok': True, 'beta': -50., 'A': 15., 'clip_frac': .5, 'edge': False}
        self.assertNotEqual(demo.decide(far, self.cfg, {})['kind'], 'arrive')     # far + clipped: not arrived
        lines = []
        caps = [(float(a), 15.*(1+.003*(a < -30)*abs(a))) for a in range(-60, 61, 20) for _ in range(4)]

        class Esp:
            simulated = True
            def flush(self): pass
            def set(self, **k): pass
        cfg = dict(self.cfg, max_cycles=1, guess_step_m=0.)     # guess_step_m 0: the old keep-heading blind leg
        orig = demo.scan
        demo.scan = lambda esp, cfg, reverse=False, **k: (caps, {'pairs': 12, 'valid': 12, 'clipped': 6, 'max_pp': 4095,
                                                               'timeouts': 0})
        try:
            car = demo.Car(cfg, demo.load_base(), dry=True)
            moves = []
            car.move = lambda d, st, reverse=False: moves.append((d, st, reverse))
            demo.run_demo(Esp(), car, cfg, say=lines.append)
        finally:
            demo.scan = orig
        self.assertEqual(moves[0][1], 0.)                     # straight ahead, bearing ignored far away
        self.assertIn('keeping the start heading', ' '.join(lines))

    def far_replay(self, seq, **over):
        """run_demo on scripted sweeps [(beta, A, contrast, edge, unsure)]; returns (moves, say lines)."""
        it = iter(seq)
        lines, moves = [], []

        class Esp:
            simulated = True
            def set(self, **k): pass

        def analyze(c, cfg, stats=None):
            b, A, con, edge, uns = c
            return {'ok': True, 'beta': b, 'beta_scan': b+cfg['horn_zero_deg'], 'A': A, 'contrast': con,
                    'edge': edge, 'unsure': uns, 'clip_frac': 0., 'n': 48}
        cfg = dict(self.cfg, A_stop=67.91, A_far=24.04, d_far_m=1., range_exponent=.863, max_cycles=len(seq), **over)
        orig = demo.scan, demo.analyze
        demo.scan = lambda esp, cfg, reverse=False, **k: (next(it), {'pairs': 12, 'valid': 12, 'clipped': 0,
                                                                      'max_pp': 900, 'timeouts': 0})
        demo.analyze = analyze
        try:
            car = demo.Car(cfg, demo.load_base(), dry=True)
            car.move = lambda d, st, reverse=False: moves.append((d, st, reverse))
            demo.run_demo(Esp(), car, cfg, say=lines.append)
        finally:
            demo.scan, demo.analyze = orig
        return moves, lines

    def test_far_falling_loudness_turns_toward_clearest_side(self):
        # rover1 4 Dec 17:01: aimed ~20 deg right of the beacon, loudness fell while driving blind
        seq = [(18.2, 14.5, 1.29, False, False), (-0.7, 14.3, 1.37, False, False), (-32.2, 12.9, 1.17, False, False)]
        moves, lines = self.far_replay(seq, guess_step_m=0.)
        self.assertEqual([m[1] for m in moves[:2]], [0., 0.])
        self.assertGreater(moves[2][1], 30.)                  # full-lock left turn (+18 deg was the clearest off-axis)
        self.assertIn('loudness fell', ' '.join(lines))

    def test_far_bearings_used_when_spots_agree(self):
        seq = [(20., 14.5, 1.5, False, False), (24., 15.5, 1.6, False, False), (22., 16.5, 1.5, False, False)]
        moves, lines = self.far_replay(seq, guess_step_m=0.)
        self.assertEqual(moves[0][1], 0.)
        self.assertGreater(moves[2][1], 0.)                   # third agreeing clear sweep: steer left
        self.assertIn('clear sweeps agree', ' '.join(lines))
        moves, _ = self.far_replay([(20., 14.5, 1.2, False, False), (24., 15.5, 1.2, False, False),
                                    (22., 16.5, 1.2, False, False)], guess_step_m=0.)
        self.assertEqual([m[1] for m in moves], [0., 0., 0.])  # low contrast: not trusted, still blind

    def test_far_blind_leg_is_bounded(self):
        seq = [(b, 14.5+.6*i, 1.2, False, False) for i, b in enumerate([30., -20., 25., 28.])]
        moves, lines = self.far_replay(seq, guess_step_m=0.)
        self.assertEqual([m[1] for m in moves[:3]], [0., 0., 0.])
        self.assertIn('driven blind', ' '.join(lines))
        self.assertNotEqual(moves[3][1], 0.)

    def test_unreliable_bearing_short_step_on_best_guess(self):
        seq = [(30., 14.5, 1.2, False, False), (-10., 14.6, 1.2, False, False), (60., 14.7, 1.2, False, True)]
        moves, lines = self.far_replay(seq)
        L = self.cfg['wheelbase_m']
        turns = [math.degrees(d*math.tan(math.radians(st))/L) for d, st, _ in moves]
        self.assertTrue(all(abs(d-self.cfg['guess_step_m']) < 1e-9 for d, _, _ in moves))   # short steps only
        self.assertAlmostEqual(turns[0], 15., places=6)       # half of +30, left
        self.assertTrue(turns[1] < 0)                         # guess = lower median of room +30, +5 -> -10 from psi +15
        self.assertTrue(all(abs(t) <= self.cfg['guess_max_turn_deg']+1e-6 for t in turns))
        self.assertIn('best guess', ' '.join(lines))

    def test_continuous_far_phase_matches_run(self):
        # rover1 4 Dec 17:01 sweeps: continuous must take the same far-phase moves as run
        seq = [(18.2, 14.5, 1.29, False, False), (-0.7, 14.3, 1.37, False, False), (-32.2, 12.9, 1.17, False, False),
               (-40.2, 11.0, 1.21, False, True), (55.5, 13.6, 1.67, True, False)]
        run_moves, run_lines = self.far_replay(seq)
        it = iter(seq)
        moves, lines = [], []

        class Esp:
            simulated = True
            def set(self, **k): pass

        def analyze(c, cfg, stats=None):
            b, A, con, edge, uns = c
            return {'ok': True, 'beta': b, 'beta_scan': b+cfg['horn_zero_deg'], 'A': A, 'contrast': con,
                    'edge': edge, 'unsure': uns, 'clip_frac': 0., 'n': 48}
        cfg = dict(self.cfg, A_stop=67.91, A_far=24.04, d_far_m=1., range_exponent=.863)
        orig = demo.scan, demo.analyze
        demo.scan = lambda esp, cfg, reverse=False, **k: (next(it), {'pairs': 12, 'valid': 12, 'clipped': 0,
                                                                      'max_pp': 900, 'timeouts': 0})
        demo.analyze = analyze
        try:
            car = demo.Car(cfg, demo.load_base(), dry=True)
            car.move = lambda d, st, reverse=False: moves.append((d, st, reverse))
            demo.run_cruise(Esp(), car, cfg, say=lines.append, max_cycles=len(seq), finish=True)
        finally:
            demo.scan, demo.analyze = orig
        self.assertEqual(len(moves), len(run_moves))
        for m, r in zip(moves, run_moves):
            self.assertAlmostEqual(m[0], r[0]); self.assertAlmostEqual(m[1], r[1]); self.assertEqual(m[2], r[2])
        self.assertIn('loudness fell', ' '.join(lines))

    def test_fusion_takes_most_confident_and_unsure_steps_short(self):
        cfg = dict(self.cfg, A_stop=67.91, range_exponent=.863)
        state = {'psi': 0.}
        sweep = lambda b, con, uns=False: {'ok': True, 'beta': b, 'beta_scan': b, 'A': 12., 'contrast': con,
                                           'edge': False, 'unsure': uns, 'clip_frac': 0.}
        demo.fuse(sweep(30., 1.2), cfg, state, say=lambda *a: None)
        demo.fuse(sweep(-20., 1.6, True), cfg, state, say=lambda *a: None)
        f, probe = demo.fuse(sweep(10., 1.3), cfg, state, say=lambda *a: None)
        self.assertFalse(probe)
        self.assertEqual(f['beta'], -20.)                     # highest contrast wins, even though unsure; no averaging
        self.assertTrue(f['unsure'])
        act = demo.decide(f, cfg, {})
        short = demo.shorten(act, cfg['guess_step_m'])
        self.assertAlmostEqual(short['dist'], cfg['guess_step_m'])
        L = self.cfg['wheelbase_m']
        turn = lambda a: a['dist']*math.tan(math.radians(a['steer']))/L
        self.assertAlmostEqual(turn(short), turn(act), places=6)   # same heading change, shorter drive

    def test_flat_sweep_is_unsure_not_edge(self):
        caps = [(float(a), 20.*(1+.004*abs(a))) for a in range(-60, 61, 20) for _ in range(4)]   # U-shaped
        s = demo.analyze(caps, self.cfg)
        self.assertTrue(s['ok'] and s['unsure'])
        self.assertFalse(s['edge'])

    def test_far_stop_listen_reflective(self):
        rows = self.sim(['--corridor', '4', '--horn-sigma', '50', '--horn-floor', '.2', '--r-min', '3.0',
                         '--r-max', '3.3', '--beta-max', '4', '--aim', '10', '--rev-lobes', '.5', '--trimmed'], 10)
        self.assertGreaterEqual(sum(map(self.ok, rows)), 8)
        self.assertEqual(sum(r['min_clear'] <= 0 for r in rows), 0)

    def test_continuous_run_arrives(self):
        rows = self.sim(['--corridor', '4', '--horn-sigma', '50', '--horn-floor', '.2', '--r-min', '3.0',
                         '--r-max', '3.3', '--beta-max', '10', '--aim', '10', '--rev-lobes', '.5', '--continuous'], 8)
        self.assertGreaterEqual(sum(map(self.ok, rows)), 7)
        self.assertGreaterEqual(sum(r['time'] < 170 for r in rows), 6)   # far phase is run's: standing sweeps, short steps
        for r in rows:      # run's scan loop only for the finish, after the hand-over
            k = next((i for i, l in enumerate(r['log']) if 'finishing like run' in l), len(r['log']))
            self.assertFalse(any('[scan' in l for l in r['log'][:k]))

    def test_trim_fit_handles_weak_wheel_response(self):
        L, k0 = .138, 2*-.05/.55**2                     # 5 cm right over 55 cm at trim 0
        trim, gain, how = demo.fit_trim([{'trim': 0., 'kappa': k0}], L)
        self.assertEqual(how, 'nominal')
        self.assertAlmostEqual(trim, 2.6, places=1)
        k1 = k0+.3*math.radians(2.6)/L                  # wheels follow the servo only 0.3x: still drifts at +2.6
        trim, gain, how = demo.fit_trim([{'trim': 0., 'kappa': k0}, {'trim': 2.6, 'kappa': k1}], L)
        self.assertEqual(how, 'fit')
        self.assertAlmostEqual(gain, .3, places=2)
        self.assertAlmostEqual(trim, 2.6/.3, places=1)

    def test_trim_fit_brackets_nonlinear_slack(self):
        L = .138
        tests = [{'trim': 6., 'kappa': -.68}, {'trim': 7.9, 'kappa': .52}, {'trim': 0., 'kappa': -.32}]
        trim, gain, how = demo.fit_trim(tests, L)
        self.assertEqual(how, 'bracket')
        self.assertAlmostEqual(trim, 6+1.9*.68/1.2, places=2)

    def test_continuous_start_m(self):
        rows = self.sim(['--corridor', '4', '--horn-sigma', '50', '--horn-floor', '.2', '--r-min', '1.9', '--r-max', '2.1',
                         '--beta-max', '8', '--aim', '10', '--trimmed', '--rev-lobes', '.5', '--set', 'start_m=2.0',
                         '--continuous'], 8)
        self.assertEqual(sum(map(self.ok, rows)), 8)
        self.assertTrue(all('straight leg' in r['log'][1] for r in rows))    # after the first sweep, as in run

    def test_cruise_follow_never_stops_to_sweep(self):
        rows = self.sim(['--aim', '20', '--follow', '--cruise', '--target', 'straight', '--target-speed', '0.05',
                         '--beta-max', '25', '--r-min', '1.2', '--r-max', '1.8', '--follow-s', '75'], 4)
        self.assertEqual(sum(r['min_clear'] <= 0 for r in rows), 0)
        self.assertTrue(all(r['final_r'] < 1.2 for r in rows))
        for r in rows:
            sweeps = [l for l in r['log'] if '[sweep' in l]
            self.assertTrue(sweeps)            # sweeps stand still by default (moving sweeps failed on rover1)
            self.assertFalse(any('drive:' in l or '[scan' in l for l in r['log']))   # no stop-listen steps

    def test_cruise_creep_guard_stops_when_loud(self):
        esp = fake_esp(lambda phi: 500.)                       # far louder than the follow stop level
        cfg = dict(self.cfg, settle_ms=300)
        car = demo.Car(cfg, demo.load_base(), dry=True)
        stops = []
        car.stop = lambda: stops.append(1)
        caps, stats = demo.creep_scan(esp, car, cfg, reverse=False, creep=True)
        self.assertTrue(stops)
        self.assertEqual(demo.car_moving(car), 0)

    def test_speedy_with_real_classes(self):
        """Real Esp (byte-level firmware emulation) and real Car (dry) through scan -> track -> scan."""
        esp = fake_esp(lambda phi: 60.*math.exp(-.35*((phi-15.)/60.)**2))
        cfg = dict(self.cfg, settle_ms=300, speedy_settle_ms=150, speedy_max_s=.3, A_stop=200., max_cycles=2,
                   speed_fwd_mps=.08)
        car = demo.Car(cfg, demo.load_base(), dry=True)
        lines = []
        res = demo.run_demo(esp, car, cfg, speedy=True, say=lines.append)
        text = '\n'.join(lines)
        self.assertIn('>> tracking while driving', text)
        self.assertIn('<< stopped (leg limit)', text)
        self.assertIn('S150', esp.ser.commands)                 # tracking settle sent ...
        self.assertIn('S300', esp.ser.commands[esp.ser.commands.index('S150'):])   # ... and restored after
        self.assertIn('D30', esp.ser.commands)
        self.assertEqual(res['outcome'], 'max_cycles')

    def test_pair_estimate(self):
        c2 = -.35
        for beta, phi_c in [(0., 0.), (12., 0.), (-20., -5.), (25., 30.)]:
            lnA = lambda phi: math.log(80.)+c2*((phi-beta)/60.)**2
            pair = {'phi_m': phi_c-30., 'phi_p': phi_c+30., 'Am': math.exp(lnA(phi_c-30.)),
                    'Ap': math.exp(lnA(phi_c+30.)), 'flags': 1}
            b, a = demo.pair_estimate(pair, c2)
            self.assertAlmostEqual(b, beta, delta=.5)
            self.assertAlmostEqual(a, 80., delta=.5)
        self.assertIsNone(demo.pair_estimate(dict(pair, flags=3), c2))     # clipped pair
        self.assertEqual(demo.clamp_c2(.2), -.35)                           # flat sweep -> typical curvature


if __name__ == '__main__':
    unittest.main()
