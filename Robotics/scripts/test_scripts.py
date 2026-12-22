"""Tests for the Sprint 3 scripts (no ROS needed):  python3 -m pytest Robotics/scripts -q"""
import math
import random
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import offline_compare as oc  # noqa: E402  (also puts pan_tilt_bringup and predictors on the path)
from pan_tilt_bringup.core import demo_flight  # noqa: E402


def rms(errors):
    return math.sqrt(sum(e * e for e in errors) / len(errors))


def test_kalman_beats_no_predictor_when_the_head_lags_by_the_lead():
    flight = demo_flight(seconds=80)
    none = oc.run(flight, oc.NoPredictor(), 10.0, 0.3, random.Random(1), 10.0)
    kalman = oc.run(flight, oc.Kalman(10.0), 10.0, 0.3, random.Random(1), 10.0)
    assert rms(kalman) < 0.5 * rms(none)


def test_a_perfect_head_with_no_noise_points_exactly():
    flight = demo_flight(seconds=30)
    errors = oc.run(flight, oc.NoPredictor(), 0.0, 1e-4, random.Random(1), 5.0)
    assert rms(errors) < 0.01      # almost no lag, no noise: the head sits on the aircraft


def test_score_final_makes_a_table(tmp_path):
    for method, noise in (("pid_only", 0.12), ("kalman", 0.03)):
        for kind in ("turn", "climb"):
            rows = ["t,az_true,el_true,az_pointing,el_pointing"]
            rng = random.Random(3)
            for i in range(1500):
                t = i * 0.02
                rows.append(f"{t:.3f},{30 + 0.1 * t:.4f},20.0,{30 + 0.1 * t + rng.gauss(0, noise):.4f},20.0")
            (tmp_path / f"{method}_{kind}.csv").write_text("\n".join(rows) + "\n")
    out = tmp_path / "table.md"
    subprocess.run([sys.executable, str(HERE / "score_final.py"), str(tmp_path), "--kinds", "turn,climb", "--out", str(out)],
                   check=True, capture_output=True)
    text = out.read_text()
    assert "| turn |" in text and "| climb |" in text and "Kalman (Marwa)" in text and "all types" in text
