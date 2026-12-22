"""Accuracy comparison WITHOUT ROS: no predictor / Kalman (Marwa) / AI (Jasim), same stand-in chain as the live system.

It repeats what `pan_tilt_bringup` does, with the same maths (`core.py`):
  flight (true position, every 0.1 s) -> + Gaussian noise -> predictor -> pan/tilt angles -> head with a lag (50 Hz)
and scores the angle between where the head points and where the aircraft IS (now), like `check_log.py --lead 0`.

  python3 Robotics/scripts/offline_compare.py                          # no predictor and Kalman
  python3 Robotics/scripts/offline_compare.py --model ~/ai_predictor.pt  # plus the AI (needs torch)
  options: --lag 0.3 --noise 10 --seconds 120 --skip 10 --seeds 3 --out results.md

Needs numpy. The flights are the test flights from `python3 Robotics/flights/make_flights.py --batch`.
This is a replica of the stand-in chain (no Gazebo, no ROS timing jitter), so numbers agree with the live
stand-in runs to within about 0.01 deg but are not the same run.
"""
import argparse
import math
import random
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "Robotics/ros2_ws/src/pan_tilt_bringup"))
sys.path.insert(0, str(ROOT / "Robotics/ros2_ws/src/predictors"))
from pan_tilt_bringup.core import add_noise, lag_step, pan_tilt_for, read_flight  # noqa: E402
from predictors.aircraft_kalman import AircraftKalman  # noqa: E402

KINDS = ("straight", "turn", "climb", "waypoint", "random")
LEAD_S = 0.3
TICK = 0.02            # the stand-in head updates at 50 Hz


class NoPredictor:
    def update(self, t, p):
        return p


class Kalman:
    def __init__(self, sigma):
        self.kf = AircraftKalman(sigma)

    def update(self, t, p):
        self.kf.update(t, p)
        return tuple(self.kf.look_ahead(LEAD_S))


class AI:
    def __init__(self, path):
        import collections
        import torch
        from predictors.ai_model import WINDOW, load_model, predict_position
        torch.set_num_threads(1)
        self.model, _ = load_model(path)
        self.hist = collections.deque(maxlen=WINDOW)
        self.window, self.predict = WINDOW, predict_position

    def update(self, t, p):
        self.hist.append(p)
        if len(self.hist) < self.window:     # same as the node: pass the measurement through at first
            return p
        return tuple(self.predict(self.model, np.array(self.hist)))


def direction(pan, tilt):
    return (math.cos(tilt) * math.cos(pan), math.cos(tilt) * math.sin(pan), math.sin(tilt))


def angle_deg(u, v):
    n = math.sqrt(sum(a * a for a in u)) * math.sqrt(sum(b * b for b in v))
    return math.degrees(math.acos(max(-1.0, min(1.0, sum(a * b for a, b in zip(u, v)) / n))))


def run(flight, predictor, noise, lag, rng, skip):
    """One flight: returns the pointing errors (degrees) after `skip` seconds."""
    pan = tilt = 0.0
    cmd = (0.0, 0.0)
    errors = []
    for i, (t, x, y, z) in enumerate(flight):
        target = predictor.update(t, add_noise((x, y, z), noise, rng))
        cmd = pan_tilt_for(target)
        for _ in range(5):                                   # 5 head updates of 0.02 s per 0.1 s measurement
            pan = lag_step(pan, cmd[0], TICK, tau=lag)
            tilt = lag_step(tilt, cmd[1], TICK, tau=lag)
            if t >= skip:
                errors.append(angle_deg(direction(pan, tilt), (x, y, z)))
    return errors


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--flights", default=str(ROOT / "Robotics/flights/trajectories/test"))
    ap.add_argument("--lag", type=float, default=0.3, help="head lag in seconds (tau of the stand-in head)")
    ap.add_argument("--noise", type=float, default=10.0, help="measurement noise sigma in metres")
    ap.add_argument("--seconds", type=float, default=120.0, help="use only the first N seconds of each flight")
    ap.add_argument("--skip", type=float, default=10.0, help="ignore the first N seconds (the head turns onto the aircraft)")
    ap.add_argument("--seeds", type=int, default=3, help="noise seeds per flight")
    ap.add_argument("--per-kind", type=int, default=3, help="flights per type")
    ap.add_argument("--model", default="", help="ai_predictor.pt (needs torch); leave empty to skip the AI")
    ap.add_argument("--out", default="", help="also write the table to this markdown file")
    a = ap.parse_args()

    methods = {"No predictor": lambda: NoPredictor(), "Kalman (Marwa)": lambda: Kalman(a.noise)}
    if a.model:
        ai = AI(a.model)
        methods["AI (Jasim)"] = lambda: _fresh_ai(ai)
    rows, per_method = [], {m: [] for m in methods}
    for kind in KINDS:
        files = sorted(Path(a.flights).glob(f"traj_{kind}_*.csv"))[:a.per_kind]
        if not files:
            sys.exit(f"no flights of type {kind} in {a.flights}: run python3 Robotics/flights/make_flights.py --batch")
        cells = {}
        for name, make in methods.items():
            errs = []
            for f in files:
                flight = [r for r in read_flight(f) if r[0] <= a.seconds]
                for s in range(a.seeds):
                    errs += run(flight, make(), a.noise, a.lag, random.Random(1000 * s + 7), a.skip)
            rms, mx = math.sqrt(sum(e * e for e in errs) / len(errs)), max(errs)
            cells[name] = (rms, mx)
            per_method[name].append(errs)
        rows.append((kind, cells))
        print(kind, {k: f"{v[0]:.3f}" for k, v in cells.items()}, flush=True)

    names = list(methods)
    out = [f"Pointing error vs where the aircraft IS now, degrees, RMS (max). Head lag {a.lag} s, noise {a.noise} m, "
           f"first {a.seconds:.0f} s of {a.per_kind} test flights per type x {a.seeds} noise seeds, first {a.skip:.0f} s skipped.", "",
           "| Flight | " + " | ".join(names) + " |", "|---|" + "---|" * len(names)]
    for kind, cells in rows:
        best = min(cells[n][0] for n in names)
        out.append(f"| {kind} | " + " | ".join(
            (f"**{cells[n][0]:.3f}**" if cells[n][0] == best else f"{cells[n][0]:.3f}") + f" ({cells[n][1]:.2f})" for n in names) + " |")
    allr = {n: math.sqrt(sum(e * e for es in per_method[n] for e in es) / sum(len(es) for es in per_method[n])) for n in names}
    out.append("| **all types** | " + " | ".join(f"**{allr[n]:.3f}**" for n in names) + " |")
    text = "\n".join(out)
    print("\n" + text)
    if a.out:
        Path(a.out).write_text(text + "\n")


def _fresh_ai(ai):
    ai.hist.clear()
    return ai


if __name__ == "__main__":
    main()
