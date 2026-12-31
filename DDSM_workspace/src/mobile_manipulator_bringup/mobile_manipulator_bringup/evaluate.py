"""Phase H - aggregate trial logs into a results table (+ plots).

    ros2 run mobile_manipulator_bringup evaluate [--out ~/.ros/results]

Reads
  ~/.ros/mission_logs/mission_*.json        (mission_coordinator)
  ~/.ros/so101_tests/pick_place_*.json      (so101_manipulation pick_place_demo)
  ~/.ros/so101_tests/*/summary.json         (arm_smoke_test)
  ~/.ros/odom_calibration_*.json            (odom_calibration)
and writes results.md (+ PNG plots if matplotlib is available).
"""
import argparse
import glob
import json
import os
from collections import Counter

import numpy as np


def load(pattern):
    out = []
    for p in sorted(glob.glob(os.path.expanduser(pattern))):
        try:
            with open(p) as f:
                out.append((p, json.load(f)))
        except (OSError, json.JSONDecodeError):
            pass
    return out


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default=os.path.join(os.path.expanduser('~'), '.ros', 'results'))
    a, _ = ap.parse_known_args(argv)
    os.makedirs(a.out, exist_ok=True)
    md = ['# Evaluation results', '']

    missions = load(os.path.expanduser('~/.ros/mission_logs/mission_*.json'))
    if missions:
        ok = [m for _, m in missions if m.get('outcome') == 'SUCCESS']
        times = [m['total_time'] for m in ok if 'total_time' in m]
        errs = [m['placement_error_xy_m'] * 1000 for _, m in missions if 'placement_error_xy_m' in m]
        fails = Counter(m.get('failure', '').split(':')[0] for _, m in missions if m.get('outcome') != 'SUCCESS')
        md += ['## Integrated missions', '',
               f'- runs: {len(missions)}, success: {len(ok)} ({100 * len(ok) / len(missions):.0f} %)',
               f'- completion time (successful): mean {np.mean(times):.0f} s, min {np.min(times):.0f} s, '
               f'max {np.max(times):.0f} s' if times else '- completion time: n/a',
               f'- placement error xy: mean {np.mean(errs):.1f} mm, max {np.max(errs):.1f} mm (n={len(errs)})'
               if errs else '- placement error: n/a (no ground truth)',
               '- failure reasons: ' + (', '.join(f'{k or "unknown"} x{v}' for k, v in fails.items()) or 'none'),
               '']
        states = {}
        for _, m in missions:
            for s in m.get('states', []):
                states.setdefault(s['state'], []).append(s['duration'])
        if states:
            md += ['| state | mean [s] | max [s] | n |', '|---|---|---|---|']
            md += [f'| {k} | {np.mean(v):.1f} | {np.max(v):.1f} | {len(v)} |' for k, v in states.items()]
            md.append('')

    pp = load(os.path.expanduser('~/.ros/so101_tests/pick_place_*.json'))
    if pp:
        trials = [t for _, d in pp for t in d.get('trials', [])]
        ok = [t for t in trials if t.get('success')]
        errs = [t['placement_error_xy_mm'] for t in ok if 'placement_error_xy_mm' in t]
        md += ['## Standalone pick-and-place', '',
               f'- trials: {len(trials)}, success: {len(ok)} ({100 * len(ok) / max(1, len(trials)):.0f} %)',
               f'- placement error: mean {np.mean(errs):.1f} mm, max {np.max(errs):.1f} mm' if errs else '',
               '- failures: ' + ('; '.join(t.get('reason', '') for t in trials if not t.get('success')) or 'none'),
               '']

    smoke = load(os.path.expanduser('~/.ros/so101_tests/*/summary.json'))
    if smoke:
        _, s = smoke[-1]
        md += ['## Arm controller smoke test (latest)', '', f'- overall: {"PASS" if s.get("pass") else "FAIL"}', '',
               '| joint | dir | final err [rad] | overshoot [%] | settling [s] | pass |', '|---|---|---|---|---|---|']
        for j, rows in s.get('joints', {}).items():
            for sign, r in zip('+-', rows):
                md.append(f'| {j} | {sign} | {r.get("final_error", float("nan")):.4f} | '
                          f'{r.get("overshoot_pct", float("nan")):.1f} | {r.get("settling_time", float("nan")):.2f} | '
                          f'{"yes" if r.get("pass") else "no"} |')
        md.append('')

    odo = load(os.path.expanduser('~/.ros/odom_calibration_*.json'))
    if odo:
        _, o = odo[-1]
        md += ['## Odometry (latest calibration run)', '',
               f'- straight-line scale error: {o["straight"]["scale_error_pct"]:.1f} %',
               f'- spin yaw error: {o["spin"]["yaw_scale_error_pct"]:.1f} % '
               f'-> suggested wheel_separation_effective {o["spin"]["suggested_wheel_separation"]:.3f} m',
               f'- arc end-point error: {o["arc"]["end_point_error_m"] * 1000:.0f} mm', '']

    if len(md) == 2:
        md.append('No logs found yet - run the tests/missions first.')
    path = os.path.join(a.out, 'results.md')
    with open(path, 'w') as f:
        f.write('\n'.join(x for x in md if x is not None) + '\n')
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        if missions:
            vals = [m.get('total_time', 0) for _, m in missions]
            cols = ['tab:green' if m.get('outcome') == 'SUCCESS' else 'tab:red' for _, m in missions]
            fig, ax = plt.subplots(figsize=(7, 3))
            ax.bar(range(1, len(vals) + 1), vals, color=cols)
            ax.set_xlabel('mission run')
            ax.set_ylabel('time [s]')
            ax.set_title('Mission duration (green = success)')
            fig.savefig(os.path.join(a.out, 'missions.png'), dpi=120, bbox_inches='tight')
    except ImportError:
        pass
    print(open(path).read())
    print(f'written {path}')


if __name__ == '__main__':
    main()
