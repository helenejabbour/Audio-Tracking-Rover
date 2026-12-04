#!/usr/bin/env python3
"""Slow open-loop motion for the target rover (rover2), to test `rover.demo run --follow`.

Standalone: copy this one file to rover2. Needs only the SunFounder picar library (no repo, no numpy).
The speaker rides on rover2 facing backwards (toward the follower), at horn height.

Patterns
  test      drive forward --move-s seconds once, then stop (direction and speed check; tape the distance)
  stopgo    move --move-s, pause --pause-s, repeat (default; average speed = v * move / (move + pause))
  straight  move continuously
  arc       move continuously with the wheels at --steer (+ = left)
  zigzag    stop-go with the wheels alternating +/- --steer every --zig-s seconds of motion

  python3 target_drive.py --pattern test --move-s 3                 # how far does PWM 35 go in 3 s?
  python3 target_drive.py                                            # stop-go, PWM 35, 1.5 s / 2.5 s, 90 s
  python3 target_drive.py --pattern arc --steer 15 --pwm 30 --duration 60
  python3 target_drive.py --dry                                      # print the schedule, no motors

Ctrl+C stops the motors at once. A low PWM may not start the car from rest, so every start gets a short
kick (--kick-pwm for --kick-s) before dropping to --pwm. Log: target_<time>.csv in the current folder.
"""
import argparse
import csv
import os
import sys
import time

DB_DEFAULT = '/home/pi/SunFounder_PiCar/picar/config'


def check_db(path):
    """picar.filedb silently uses defaults for a missing file and never reads the file's last line."""
    if not os.path.isfile(path):
        print('WARNING: %s not found: the picar library will use default calibration '
              '(steering offset 0, motor directions 1). Pass --db with the right path.' % path)
        return
    with open(path) as f:
        lines = [l for l in f.read().splitlines()]
    if lines and '=' in lines[-1] and not lines[-1].lstrip().startswith('#'):
        print('WARNING: the last line of %s (%s) is never read by picar.filedb; add a comment line '
              'after it.' % (path, lines[-1].strip()))


class Motors(object):
    def __init__(self, db, trim, dry):
        self.dry, self.trim = dry, trim
        self.front = self.back = None
        self.moving = False
        if dry:
            return
        try:
            import picar
            from picar import front_wheels, back_wheels
        except ImportError:
            sys.exit('picar library not found: run this on rover2 (SunFounder_PiCar installed)')
        check_db(db)
        picar.setup()
        self.front = front_wheels.Front_Wheels(db=db)
        self.back = back_wheels.Back_Wheels(db=db)
        self.stop()
        self.steer(0.)

    def steer(self, deg):
        """deg: + = left. SunFounder servo angle 90 = straight, lower = left."""
        angle = int(round(max(45., min(135., 90.-(deg+self.trim)))))
        if self.front is not None:
            self.front.turn(angle)
        return angle

    def go(self, pwm, kick_pwm, kick_s, reverse=False):
        if self.dry:
            self.moving = True
            return
        (self.back.backward if reverse else self.back.forward)()
        if not self.moving and kick_s > 0 and kick_pwm > pwm:
            self.back.speed = int(kick_pwm)
            time.sleep(kick_s)
        self.back.speed = int(pwm)
        self.moving = True

    def stop(self):
        self.moving = False
        if self.back is not None:
            self.back.speed = 0
            self.back.stop()

    def close(self):
        self.stop()
        self.steer(0.)


def plan(a):
    """(moving, steer_deg) as a function of elapsed time since the start."""
    cycle = a.move_s+a.pause_s

    def at(t):
        if a.pattern == 'test':
            return (t < a.move_s, 0.)
        if a.pattern == 'straight':
            return (True, 0.)
        if a.pattern == 'arc':
            return (True, a.steer)
        if a.pattern in ('stopgo', 'zigzag'):
            k, phase = divmod(t, cycle)
            moving = phase < a.move_s
            if a.pattern == 'stopgo':
                return (moving, 0.)
            moved = k*a.move_s+min(phase, a.move_s)            # seconds of motion so far
            side = 1. if int(moved//a.zig_s) % 2 == 0 else -1.
            return (moving, side*a.steer)
        raise ValueError(a.pattern)
    return at


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--pattern', default='stopgo', choices=['test', 'stopgo', 'straight', 'arc', 'zigzag'])
    p.add_argument('--pwm', type=float, default=35., help='cruise PWM 0-100 (default 35)')
    p.add_argument('--kick-pwm', type=float, default=60.)
    p.add_argument('--kick-s', type=float, default=.15)
    p.add_argument('--move-s', type=float, default=1.5)
    p.add_argument('--pause-s', type=float, default=2.5)
    p.add_argument('--steer', type=float, default=15., help='arc / zigzag wheel angle, deg, + = left')
    p.add_argument('--zig-s', type=float, default=4., help='zigzag: seconds of motion per side')
    p.add_argument('--trim', type=float, default=0., help='added to every wheel angle; + = left (rover2 pulls right -> +)')
    p.add_argument('--duration', type=float, default=90.)
    p.add_argument('--countdown', type=float, default=5.)
    p.add_argument('--reverse', action='store_true', help='drive backward instead of forward')
    p.add_argument('--db', default=DB_DEFAULT, help='SunFounder picar config file')
    p.add_argument('--dry', action='store_true', help='print the schedule, no motors')
    a = p.parse_args()
    if not 0 <= a.pwm <= 100 or not 0 <= a.kick_pwm <= 100:
        p.error('PWM must be 0-100')
    if a.pattern == 'test':
        a.duration = a.move_s+.5
    at = plan(a)

    motors = Motors(a.db, a.trim, a.dry)
    name = 'target_%s.csv' % time.strftime('%Y%m%dT%H%M%S')
    duty = a.move_s/(a.move_s+a.pause_s) if a.pattern in ('stopgo', 'zigzag') else 1.
    print('rover2: %s, PWM %g (kick %g for %.2f s), %s, trim %+g deg, %g s%s'
          % (a.pattern, a.pwm, a.kick_pwm, a.kick_s,
             'move %.1f s / pause %.1f s (%.0f %% moving)' % (a.move_s, a.pause_s, 100*duty)
             if a.pattern in ('stopgo', 'zigzag') else 'continuous',
             a.trim, a.duration, ', DRY RUN' if a.dry else ''))
    try:
        for k in range(int(a.countdown), 0, -1):
            print('  starting in %d...' % k)
            time.sleep(1.)
        state = None
        start = time.monotonic()
        with open(name, 'w') as f:
            w = csv.writer(f)
            w.writerow(['t_s', 'moving', 'steer_deg', 'servo', 'pwm', 'reverse'])
            while True:
                t = time.monotonic()-start
                if t >= a.duration:
                    break
                moving, steer = at(t)
                if (moving, steer) != state:
                    servo = motors.steer(steer)
                    if moving:
                        motors.go(a.pwm, a.kick_pwm, a.kick_s, a.reverse)
                    else:
                        motors.stop()
                    w.writerow(['%.2f' % t, int(moving), steer, servo, a.pwm if moving else 0, int(a.reverse)])
                    f.flush()
                    print('  %6.1f s  %-5s wheels %+3.0f deg%s'
                          % (t, 'GO' if moving else 'pause', steer, '  PWM %g' % a.pwm if moving else ''))
                    state = (moving, steer)
                time.sleep(.02)
        print('done (%g s). Log: %s' % (a.duration, os.path.abspath(name)))
    except KeyboardInterrupt:
        print('\nstopped')
    finally:
        motors.close()


if __name__ == '__main__':
    main()
