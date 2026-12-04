"""Repeatable target motion profile. Commands are open loop; logs are not ground truth."""
import argparse
import csv
import time
from .config import load_config,create_run
from .hardware import MotorProcess


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--config');p.add_argument('--speed',type=float,default=.18)
    p.add_argument('--duration',type=float,default=15);p.add_argument('--steering-deg',type=float,default=0)
    p.add_argument('--profile',help='piecewise-constant profile "t:speed:steer_deg,..." from t = 0, e.g. '
                   '"0:0.10:0,20:0:0,27:0.10:0" (stop-and-go); overrides --speed/--steering-deg')
    p.add_argument('--drive',action='store_true');a=p.parse_args();cfg=load_config(a.config)
    import numpy as np
    segs=[(0.,a.speed,a.steering_deg)]
    if a.profile:
        segs=sorted(tuple(float(x) for x in seg.split(':')) for seg in a.profile.split(','))
        if segs[0][0]!=0:p.error('--profile must start at t = 0')
    if not (all(0<=v<=cfg['max_speed'] and abs(d)<=cfg['max_steer_deg'] for _,v,d in segs) and a.duration>0):
        p.error('profile exceeds configured limits')
    out=create_run('target_profile',cfg);motor=MotorProcess(cfg,a.drive)
    try:
        with (out/'commands.csv').open('w',newline='') as f:
            w=csv.writer(f);w.writerow(['elapsed_s','speed_mps','steering_deg'])
            start=time.monotonic()
            while time.monotonic()-start<a.duration:
                t=time.monotonic()-start;_,v,d=[s for s in segs if s[0]<=t][-1]
                motor.send(v,np.deg2rad(d));w.writerow([t,v,d]);f.flush()
                time.sleep(cfg['dt'])
    except KeyboardInterrupt:pass
    finally:motor.close()
    print(out)


if __name__=='__main__':main()
