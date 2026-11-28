"""Phase C1 - reachable workspace / approach-direction report for the SO-101.

    ros2 run so101_manipulation workspace_report                # uses installed so101.urdf
    ros2 run so101_manipulation workspace_report --urdf path/to/so101.urdf --out ~/so101_ws_report

For a grid of target points at a given height (arm base frame) it records
which approach tilts (0 = vertical top-down ... 60 deg) have a valid IK
solution, and the manipulability there.  Output:
    workspace_z<h>.csv   x, y, z, min_feasible_tilt_deg, manipulability
    workspace_z<h>.png   map (if matplotlib is available)
    summary.txt          max top-down reach, max reach with any tilt
This is what the mission uses to choose base approach offsets in Phase F.
"""
from __future__ import annotations

import argparse
import os

import numpy as np

from .grasp_planner import TOOL_APPROACH_AXIS, approach_vector
from .kinematics import KinematicChain


def default_urdf() -> str:
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory('so101_description'), 'urdf', 'so101.urdf')
    except Exception:  # noqa: BLE001
        here = os.path.dirname(os.path.abspath(__file__))
        return os.path.join(here, '..', '..', 'so101_description', 'urdf', 'so101.urdf')


def analyse(chain: KinematicChain, z: float, step: float = 0.02, rmax: float = 0.5,
            tilts=(0, 15, 30, 45, 60)):
    rows = []
    xs = np.arange(-0.1, rmax + 1e-9, step)
    ys = np.arange(-rmax, rmax + 1e-9, step)
    for x in xs:
        for y in ys:
            r = np.hypot(x, y)
            if r < 0.08 or r > rmax:
                continue
            best_t, man = np.nan, np.nan
            for t in tilts:
                res = chain.ik([x, y, z], approach=approach_vector(np.array([x, y]), t),
                               tool_axis=TOOL_APPROACH_AXIS, n_random_seeds=4, max_iter=150)
                if res.success:
                    best_t, man = t, chain.manipulability(res.q)
                    break
            rows.append((x, y, z, best_t, man))
    return np.array(rows)


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--urdf', default=default_urdf())
    ap.add_argument('--heights', default='0.0,0.05', help='comma separated z values [m]')
    ap.add_argument('--step', type=float, default=0.025)
    ap.add_argument('--out', default=os.path.expanduser('~/.ros/so101_workspace'))
    a, _ = ap.parse_known_args(argv)
    chain = KinematicChain.from_file(a.urdf)
    os.makedirs(a.out, exist_ok=True)
    lines = [f'URDF: {a.urdf}', f'joints: {chain.joint_names}',
             f'lower: {np.round(chain.lower, 3).tolist()}', f'upper: {np.round(chain.upper, 3).tolist()}']
    for z in [float(v) for v in a.heights.split(',')]:
        step = a.step
        data = analyse(chain, z, step)
        np.savetxt(os.path.join(a.out, f'workspace_z{z:+.2f}.csv'), data, delimiter=',',
                   header='x,y,z,min_tilt_deg,manipulability', comments='')
        ok = ~np.isnan(data[:, 3])
        r = np.hypot(data[:, 0], data[:, 1])
        top = ok & (data[:, 3] == 0)
        fwd = ok & (np.abs(data[:, 1]) < step / 2 + 1e-9)
        lines.append(f'z={z:+.3f} m: reachable cells {ok.sum()}/{len(data)}; '
                     f'max radius top-down {r[top].max() if top.any() else 0:.3f} m; '
                     f'max radius any tilt {r[ok].max() if ok.any() else 0:.3f} m; '
                     f'straight-ahead x range {data[fwd, 0].min() if fwd.any() else 0:.3f}'
                     f'..{data[fwd, 0].max() if fwd.any() else 0:.3f} m')
        try:
            import matplotlib
            matplotlib.use('Agg')
            import matplotlib.pyplot as plt
            fig, ax = plt.subplots(figsize=(6, 6))
            sc = ax.scatter(data[ok, 0], data[ok, 1], c=data[ok, 3], cmap='viridis', s=30, marker='s')
            ax.scatter(data[~ok, 0], data[~ok, 1], c='lightgrey', s=8, marker='x')
            fig.colorbar(sc, ax=ax, label='smallest feasible tilt from vertical [deg]')
            ax.set_aspect('equal')
            ax.set_xlabel('x [m] (arm forward)')
            ax.set_ylabel('y [m]')
            ax.set_title(f'SO-101 grasp workspace at z = {z:+.2f} m (arm_base_link)')
            fig.savefig(os.path.join(a.out, f'workspace_z{z:+.2f}.png'), dpi=120, bbox_inches='tight')
            plt.close(fig)
        except ImportError:
            pass
    with open(os.path.join(a.out, 'summary.txt'), 'w') as f:
        f.write('\n'.join(lines) + '\n')
    print('\n'.join(lines))
    print(f'written to {a.out}')


if __name__ == '__main__':
    main()
