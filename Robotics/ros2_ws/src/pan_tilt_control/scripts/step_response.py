"""Plot the step response for tuning. Uses the offline joint model: no ROS, no Gazebo.

    python3 scripts/step_response.py                     # gains from config/controller.yaml
    python3 scripts/step_response.py --kp 1 3 6 --out kp.png
"""
import argparse
import math
import pathlib
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import yaml

PKG = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PKG))
from pan_tilt_control.simulation import simulate                # noqa: E402
from pan_tilt_control.tracking import DEFAULT_SETTINGS, TrackingController  # noqa: E402

PAN_STEP, TILT_STEP, SECONDS = 90.0, 45.0, 6


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--params', default=PKG / 'config/controller.yaml')
    ap.add_argument('--kp', type=float, nargs='+', help='compare these kp values')
    ap.add_argument('--out', default='step_response.png')
    args = ap.parse_args()

    with open(args.params) as f:
        p = yaml.safe_load(f)['pan_tilt_controller']['ros__parameters']
    settings = {k: p[k] for k in DEFAULT_SETTINGS}
    a, t = math.radians(PAN_STEP), math.tan(math.radians(TILT_STEP))
    points = [(5000 * math.cos(a), 5000 * math.sin(a), 5000 * t)] * (SECONDS * 10 + 1)

    fig, axes = plt.subplots(3, 1, figsize=(8, 8), sharex=True)
    for kp in args.kp or [None]:
        gains = {j: {**p[j], **({'kp': kp} if kp is not None else {})} for j in ('pan', 'tilt')}
        rows = simulate(TrackingController(gains, **settings), points)
        time = [r[0] for r in rows]
        pan = [math.degrees(r[1]) for r in rows]
        tilt = [math.degrees(r[2]) for r in rows]
        label = f"kp={gains['pan']['kp']:g}"
        axes[0].plot(time, pan, label=label)
        axes[1].plot(time, tilt, label=label)
        axes[2].plot(time, [r[5] for r in rows], label=label)
        for name, angle, goal in (('pan', pan, PAN_STEP), ('tilt', tilt, TILT_STEP)):
            off = [x for x, v in zip(time, angle) if abs(v - goal) > 0.02 * goal]
            print(f'{label} {name}: settles to 2% in {off[-1]:.2f} s, '
                  f'overshoot {max(0.0, max(angle) - goal):.2f} deg')
    for ax, goal, name in ((axes[0], PAN_STEP, 'pan (deg)'), (axes[1], TILT_STEP, 'tilt (deg)')):
        ax.axhline(goal, color='grey', linestyle='--', linewidth=1)
        ax.set_ylabel(name)
    axes[2].set_ylabel('pan command (rad/s)')
    axes[2].set_xlabel('time (s)')
    axes[0].set_title('Step response (offline joint model)')
    axes[0].legend()
    for ax in axes:
        ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(args.out, dpi=150)
    print('wrote', args.out)


if __name__ == '__main__':
    main()
