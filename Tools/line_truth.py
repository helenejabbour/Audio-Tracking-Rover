"""Convert straight-line video readings into rover.evaluate_trial ground truth.

For following trials along ONE taped straight line (marks every 0.25 m), read the positions of both
rovers from a phone video every 1-2 s and type them into a CSV:

    time_s,follower_mark_m,target_mark_m
    0.0,0.00,1.75
    2.0,0.02,1.95
    ...

time_s is video time; follower_mark_m is the tape reading under the follower's HORN PIVOT, target_mark_m
under the target's SPEAKER centre. Lateral drift off the line is ignored (both y = 0, heading 0), so
this is only valid for straight-line trials; note any visible drift in the trial log.

    python Tools/line_truth.py video_marks.csv --out truth.csv
    python -m rover.evaluate_trial --config <run>/config.json --commands <run>/commands.csv \
        --ground-truth truth.csv --ground-truth-offset <s> --position-uncertainty 0.03

Sync (--ground-truth-offset): offset = elapsed_s of the first non-zero speed_mps in commands.csv minus
the video time at which the follower visibly starts to move.
"""
import argparse
import csv
import sys
from pathlib import Path


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('marks'); p.add_argument('--out', required=True)
    a = p.parse_args(argv)
    with Path(a.marks).open(newline='') as f:
        rows = list(csv.DictReader(f))
    need = {'time_s', 'follower_mark_m', 'target_mark_m'}
    if not rows or not need <= set(rows[0]):
        sys.exit(f'{a.marks}: needs columns {sorted(need)}')
    t = [float(r['time_s']) for r in rows]
    if len(t) < 3 or any(b <= a_ for a_, b in zip(t, t[1:])):
        sys.exit('need at least three rows with strictly increasing time_s')
    with Path(a.out).open('w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['time_s', 'follower_x_m', 'follower_y_m', 'follower_heading_rad', 'target_x_m', 'target_y_m'])
        for r in rows:
            w.writerow([r['time_s'], r['follower_mark_m'], 0, 0, r['target_mark_m'], 0])
    sep = [float(r['target_mark_m'])-float(r['follower_mark_m']) for r in rows]
    print(f'wrote {a.out}: {len(rows)} rows, separation {min(sep):.2f}-{max(sep):.2f} m')


if __name__ == '__main__':
    main()
