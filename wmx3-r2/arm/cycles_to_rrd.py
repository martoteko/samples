"""Compare the smoothness of the moves in two CSV files of record_cycles in one Rerun recording.

Usage: python cycles_to_rrd.py <CSV with 3 points by joint angles> <CSV with 31 points by joint angles> <new RRD file>
The CSV files are from "move_arm.py 31 3" and "move_arm.py 31 31".
With one CSV file and no RRD file, it only prints the largest values.
"""
import csv
import sys
from pathlib import Path

import numpy as np

from kinematics import flange

CYCLE = 0.001  # Seconds between two rows.


def moves(path):
    """The two moves between A and B: seconds, tool speed [mm/s], joint accelerations and jerks."""
    with open(path, newline="") as f:
        rows = np.array([[float(x) for x in row] for row in list(csv.reader(f))[1:]])
    position, velocity = rows[:, 1:7], rows[:, 7:13]
    moving = np.abs(velocity).max(axis=1) > 0
    found, begin = [], None
    for i in range(len(rows)):
        if moving[i] and begin is None:
            begin = i
        if begin is not None and not moving[i:i + 150].any():
            found.append((begin, i))
            begin = None
    if len(found) != 4:
        raise SystemExit(f"Expected 4 moves in {path}, found {len(found)}")
    for begin, end in found[1:3]:
        part = slice(begin - 100, end + 100)
        tip = np.array([flange(a)[0] for a in position[part]]) * 1000
        speed = np.linalg.norm(np.gradient(tip, CYCLE, axis=0), axis=1)
        acceleration = np.diff(velocity[part], axis=0, prepend=0) / CYCLE
        jerk = np.diff(acceleration, axis=0, prepend=0) / CYCLE
        yield (np.arange(len(tip)) - 100) * CYCLE, speed, acceleration, jerk


results = {}
for path in sys.argv[1:3]:
    for name, move in zip(("joints", "line"), moves(path)):
        results[f"{Path(path).stem} {name}"] = move
        _, speed, acceleration, jerk = move
        print(f"{Path(path).stem} {name}: tool {speed.max():.0f} mm/s, acceleration {np.abs(acceleration).max():.2f} rad/s^2 "
              f"(first cycles {np.abs(acceleration[:104]).max():.3f}), jerk {np.abs(jerk).max():.1f} rad/s^3")

if len(sys.argv) == 4:
    import rerun as rr
    import rerun.blueprint as rrb

    output = Path(sys.argv[3])
    if output.exists():
        raise SystemExit(f"Output exists: {output}")
    three, line, many, _ = results.values()
    duration = three[0][-1] - 0.1
    with rr.RecordingStream("wmx3-r2-arm-smoothness") as stream:
        stream.save(output)
        for name, move, color in (("joints_3_points", three, (240, 120, 20)), ("joints_31_points", many, (60, 160, 80)), ("line_31_points", line, (30, 120, 240))):
            seconds, speed, acceleration, jerk = move
            time = rr.TimeColumn("time", duration=seconds)
            for plot, values in (("speed", speed), ("acceleration", acceleration[:, 0]), ("jerk", jerk[:, 0])):
                stream.log(f"{plot}/{name}", rr.SeriesLines(colors=color, widths=2), static=True)
                stream.send_columns(f"{plot}/{name}", indexes=[time], columns=rr.Scalars.columns(scalars=values))
        # Room on the left for the legends, so that they do not cover the start.
        axis = rrb.TimeAxis(view_range=rr.TimeRange(
            rr.TimeRangeBoundary.absolute(seconds=-0.6), rr.TimeRangeBoundary.absolute(seconds=duration + 0.1)))
        stream.send_blueprint(rrb.Blueprint(rrb.Vertical(
            rrb.TimeSeriesView(origin="speed", name="Tool speed [mm/s]", axis_x=axis),
            rrb.TimeSeriesView(origin="acceleration", name="joint1 acceleration [rad/s²]", axis_x=axis),
            rrb.TimeSeriesView(origin="jerk", name="joint1 jerk [rad/s³], the peaks go up to 470",
                               axis_y=rrb.ScalarAxis(range=(-20, 20), zoom_lock=True), axis_x=axis)), collapse_panels=True))
