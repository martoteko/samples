"""Combine one CSV file per mode into a Rerun recording.

Usage: python to_rrd.py <case> <directory with CSV files> <run> <new RRD file>
"""
import csv
import math
import sys
from pathlib import Path

import rerun as rr
import rerun.blueprint as rrb

# case: modes, event at t = 0, seconds to show, position range (None: no position plot), velocity range
CASES = {
    "r2-about-ros2": (["terminal-pos", "api-one"], None, (-0.1, 1.3), (-50, 1050), (-50, 1100)),
    "r2-axes-service": (["service-pos", "api-pos"], None, (-0.02, 0.15), (-5, 105), (-50, 1100)),
    "r2-cmd-vel-stamp": (["stamp-now", "stamp-zero", "stamp-ahead-1000", "stamp-ahead-3000", "stamp-behind-220", "stamp-behind-500"],
                         "last message", (-2.2, 4.4), None, (-0.3, 5.3)),
    "r2-trajectory-first-point": (["first-fresh", "first-stale", "first-current", "first-missing"], None, (-0.1, 3.2), (-0.05, 1.05), (-0.3, 1.5)),
    "r2-goal-stopped": (["goal-complete", "goal-stopped", "goal-canceled", "goal-servo-off"], "goal sent", (-0.1, 4), (-0.05, 1.05), (-0.1, 1.1)),
    "r2-servo-off-next-goal": (["next-after-stop", "next-after-servo-off"], "goal 1 sent", (-0.1, 7), (-0.05, 1.05), (-2.1, 1.1)),
}

if len(sys.argv) != 5 or sys.argv[1] not in CASES:
    raise SystemExit(__doc__)
modes, zero, times, positions, velocities = CASES[sys.argv[1]]
source, run, output = Path(sys.argv[2]), sys.argv[3], Path(sys.argv[4])
if output.exists():
    raise SystemExit(f"Output exists: {output}")
with rr.RecordingStream(f"wmx3-{sys.argv[1]}") as stream:
    stream.save(output)
    columns = []
    for mode in modes:
        with (source / f"{mode}-{run}.csv").open(encoding="utf-8", newline="") as f:
            rows = list(csv.DictReader(f))
        if zero:  # t = 0: the event.
            start = next(int(r["cycle"]) for r in rows if zero in r["event"].split(" / "))
        else:  # t = 0: the last cycle before the command of axis 0 changes.
            start = next(int(a["cycle"]) for a, b in zip(rows, rows[1:]) if a["axis0_command"] != b["axis0_command"])
        for r in rows:
            seconds = (int(r["cycle"]) - start) * float(r["cycle_ms"]) / 1000
            if not times[0] <= seconds <= times[1]:
                continue
            stream.set_time("time", duration=seconds)
            for axis in (0, 1):
                for name in ("command", "velocity"):
                    value = float(r[f"axis{axis}_{name}"])
                    # A command that is not a number breaks the line.
                    stream.log(f"{mode}/{name}/axis{axis}", rr.Scalars(value if math.isfinite(value) else math.nan))
        view = lambda name, title, limits: rrb.TimeSeriesView(
            origin=f"{mode}/{name}", name=title, axis_y=rrb.ScalarAxis(range=limits),
            axis_x=rrb.TimeAxis(view_range=rr.TimeRange(
                rr.TimeRangeBoundary.absolute(seconds=times[0]), rr.TimeRangeBoundary.absolute(seconds=times[1]))))
        velocity = view("velocity", f"{mode}: velocity", velocities)
        columns.append(rrb.Vertical(view("command", f"{mode}: position", positions), velocity) if positions else velocity)
    layout = rrb.Horizontal(*columns) if len(columns) < 5 else rrb.Grid(*columns, grid_columns=3)
    stream.send_blueprint(rrb.Blueprint(layout, collapse_panels=True))
