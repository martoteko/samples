"""Combine one CSV file per mode into a Rerun recording.

Usage: python to_rrd.py <directory with CSV files> <run> <new RRD file>
"""
import csv
import sys
from pathlib import Path

import rerun as rr
import rerun.blueprint as rrb

MODES = ["no-event-kill", "close-event-kill", "timeout-event-kill", "timeout-event-hang"]

if len(sys.argv) != 4:
    raise SystemExit(__doc__)
source, run, output = Path(sys.argv[1]), sys.argv[2], Path(sys.argv[3])
if output.exists():
    raise SystemExit(f"Output exists: {output}")
with rr.RecordingStream("wmx3-app-crash") as stream:
    stream.save(output)
    columns = []
    for mode in MODES:
        with (source / f"{mode}-{run}.csv").open(encoding="utf-8", newline="") as f:
            rows = list(csv.DictReader(f))
        end = next(int(r["cycle"]) for r in rows if r["event"])  # t = 0: the application ends.
        for r in rows:
            seconds = (int(r["cycle"]) - end) * float(r["cycle_ms"]) / 1000
            if seconds < -1.2:
                continue
            stream.set_time("time", duration=seconds)
            stream.log(f"{mode}/command", rr.Scalars(float(r["axis0_command"])))
            stream.log(f"{mode}/velocity", rr.Scalars(float(r["axis0_velocity"])))
            if r["silent_ms"]:
                stream.log(f"{mode}/silent_ms", rr.Scalars(int(r["silent_ms"])))
        view = lambda name, title, low, high: rrb.TimeSeriesView(
            origin=f"{mode}/{name}", name=title, axis_y=rrb.ScalarAxis(range=(low, high)),
            axis_x=rrb.TimeAxis(view_range=rr.TimeRange(
                rr.TimeRangeBoundary.absolute(seconds=-1.2), rr.TimeRangeBoundary.absolute(seconds=3.4))))
        columns.append(rrb.Vertical(
            view("command", f"{mode}: position", 0, 2100), view("velocity", "velocity", 0, 550),
            view("silent_ms", "silent_ms", 0, 1100)))
    stream.send_blueprint(rrb.Blueprint(rrb.Horizontal(*columns), collapse_panels=True))
