"""Check all points in the recorded command stream. Optional RRD: rerun-sdk==0.47.0."""
import argparse
import csv
import math
from pathlib import Path


def read(path):
    with path.open(newline="") as stream:
        return list(csv.DictReader(stream))


def verify(folder):
    points = read(folder / "points.csv")
    log = read(folder / "simulink.csv")
    if [int(p["ms"]) for p in points] != list(range(501)):
        raise ValueError("Expected positions from 0 to 500 ms")
    cycles = [int(row["cycle"]) for row in log]
    if not cycles or cycles != list(range(cycles[0], cycles[0] + len(log))):
        raise ValueError("Empty log or missing cycle")
    for row in log:
        if float(row["cycle_ms"]) != 1 or not all(math.isfinite(float(row[key]))
                for key in ["axis0_command", "axis0_feedback", "axis0_velocity"]):
            raise ValueError("Invalid log sample")
    # Anchor on the cycle before the first nonzero command. No best-fit time shift.
    first = next((i for i, r in enumerate(log) if float(r["axis0_command"]) != 0), 0)
    start = first - 1
    if start < 0 or start + 501 >= len(log):
        raise ValueError("Incomplete trajectory")
    samples = log[start:start + 501]
    errors = [abs(float(p["position"]) - float(r["axis0_command"]))
              for p, r in zip(points, samples)]
    if not all(e <= 1e-7 for e in errors):
        raise ValueError("Point mismatch")
    if float(log[start + 501]["axis0_velocity"]) != 0:
        raise ValueError("Expected zero command velocity after the last step")
    print(f"PASS 501 points, cycles {cycles[start]}..{cycles[start+500]}, "
          f"max command difference {max(errors):.3g}")
    print("Peak command velocity:", max(float(row["axis0_velocity"]) for row in samples))
    print("Peak absolute following error:", max(abs(float(row["axis0_command"]) -
          float(row["axis0_feedback"])) for row in samples))
    return start, points, log


def record(path, start, points, log):
    import rerun as rr
    import rerun.blueprint as bp
    rr.init("simulink_cyclic")
    rr.save(str(path))
    rr.send_blueprint(bp.Vertical(*[bp.TimeSeriesView(origin="/" + group)
                                    for group in ("position", "velocity", "error")]))
    for i, row in enumerate(log):
        k = i - start
        rr.set_time("trajectory_ms", sequence=k)
        rr.set_time("cycle", sequence=int(row["cycle"]))
        command = float(row["axis0_command"])
        feedback = float(row["axis0_feedback"])
        if 0 <= k < len(points):
            rr.log("position/reference", rr.Scalars(float(points[k]["position"])))
        rr.log("position/command", rr.Scalars(command))
        rr.log("position/feedback", rr.Scalars(feedback))
        rr.log("velocity/command", rr.Scalars(float(row["axis0_velocity"])))
        rr.log("error/command_minus_feedback", rr.Scalars(command - feedback))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--rrd", type=Path)
    args = parser.parse_args()
    data = verify(args.directory)
    if args.rrd:
        record(args.rrd, *data)
