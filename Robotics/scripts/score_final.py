"""Scores the live final test (standard library only): one table, no predictor / Kalman / AI per flight type.

  python3 Robotics/scripts/score_final.py ~/pointing_logs/final_lag0.3 [--lag 0.3 --noise 10 --skip 10 --out table.md]

Reads <method>_<type>.csv (method: pid_only, kalman, ai). Error = angle between where the head points and where the
aircraft IS now (RMS and max, degrees), after the first --skip seconds (the head turns onto the aircraft).
"""
import argparse
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from check_log import score  # noqa: E402

KINDS = ("straight", "turn", "climb", "waypoint", "random")
METHODS = (("pid_only", "No predictor"), ("kalman", "Kalman (Marwa)"), ("ai", "AI (Jasim)"))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("logs")
    ap.add_argument("--title", default="Live ROS 2 stand-in chain")
    ap.add_argument("--lag", default="", help="head lag in seconds, only for the header line")
    ap.add_argument("--noise", default="", help="noise sigma in metres, only for the header line")
    ap.add_argument("--skip", type=float, default=10.0)
    ap.add_argument("--suffix", default="", help="end of the file names before .csv, e.g. _001 for turn_001")
    ap.add_argument("--kinds", default=",".join(KINDS), help="flight types to include, comma separated")
    ap.add_argument("--out", default="")
    a = ap.parse_args()
    logs = Path(a.logs).expanduser()
    kinds = [k for k in a.kinds.split(",") if k]
    present = [(m, n) for m, n in METHODS if any((logs / f"{m}_{k}{a.suffix}.csv").exists() for k in kinds)]
    if not present:
        sys.exit(f"no logs like {logs}/pid_only_turn.csv: run run_final_tests.sh first")
    rows, sq, cnt = [], {m: 0.0 for m, _ in present}, {m: 0 for m, _ in present}
    for kind in kinds:
        cells = {}
        for m, _ in present:
            p = logs / f"{m}_{kind}{a.suffix}.csv"
            if not p.exists():
                continue
            rms, mx, n = score(str(p), lead=0.0, skip=a.skip)
            if n == 0:
                continue
            cells[m] = (rms, mx)
            sq[m] += rms * rms * n
            cnt[m] += n
        if cells:
            rows.append((kind, cells))
    head = [n for m, n in present]
    out = [f"Pointing error vs where the aircraft IS now, degrees, RMS (max). {a.title}" + (f", head lag {a.lag} s" if a.lag else "") + (f", noise {a.noise} m" if a.noise else "") + f", first {a.skip:.0f} s skipped.", "",
           "| Flight | " + " | ".join(head) + " |", "|---|" + "---|" * len(head)]
    for kind, cells in rows:
        best = min((v[0] for v in cells.values()), default=None)
        out.append(f"| {kind} | " + " | ".join(
            ("-" if m not in cells else (f"**{cells[m][0]:.3f}**" if cells[m][0] == best else f"{cells[m][0]:.3f}") + f" ({cells[m][1]:.2f})")
            for m, _ in present) + " |")
    out.append("| **all types** | " + " | ".join(f"**{math.sqrt(sq[m] / cnt[m]):.3f}**" if cnt[m] else "-" for m, _ in present) + " |")
    text = "\n".join(out)
    print(text)
    if a.out:
        Path(a.out).write_text(text + "\n")
        print("wrote", a.out)


if __name__ == "__main__":
    main()
