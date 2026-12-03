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
        state = {'last_act': {'kind': 'turn', 'reverse': False}, 'last_beta': -50.}
        a = demo.decide(dict(side, beta=-48.), self.cfg, state)   # forward turn did not help: orbit guard
        self.assertTrue(a['reverse'])
        close_side = dict(far, beta=40., A=80.)
        a = demo.decide(close_side, self.cfg, {})
        self.assertEqual((a['kind'], a['reverse']), ('turn', True))
        self.assertLess(a['steer'], 0)          # reverse with wheels right swings the nose left
        loud = dict(far, beta=8., A=95.)
        self.assertEqual(demo.decide(loud, self.cfg, {})['kind'], 'arrive')
        clipped = dict(far, A=60., clip_frac=.5)
        self.assertEqual(demo.decide(clipped, self.cfg, {})['kind'], 'arrive')

    def test_simulated_room_success_rate(self):
        sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'Tools'))
        import demo_sim
        a = types.SimpleNamespace(volume=.6, no_room=False, horn_offset=None, slip=None, d_stop=.3,
                                  r_min=1.2, r_max=2., beta_max=50., aim=25.)
        rows = [demo_sim.trial(9000+i, a, dict(demo.DEFAULTS, wheelbase_m=.138)) for i in range(30)]
        ok = sum(r['outcome'] == 'arrived' and abs(r['final_r']-.3) <= .12 and abs(r['final_b']) <= 25
                 and r['min_clear'] > 0 for r in rows)
        self.assertGreaterEqual(ok, 28)


if __name__ == '__main__':
    unittest.main()
