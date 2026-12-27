"""Combine one CSV file per mode into a Rerun recording.

Usage: python to_rrd.py <directory with CSV files> <run> <new RRD file>
"""
import csv
import sys
from pathlib import Path

import rerun as rr
import rerun.blueprint as rrb

MODES = ["block-1024-normal", "block-8-at-1020-fast", "block-1024-fast", "flag-1024-fast"]

if len(sys.argv) != 4:
    raise SystemExit(__doc__)
source, run, output = Path(sys.argv[1]), sys.argv[2], Path(sys.argv[3])
if output.exists():
    raise SystemExit(f"Output exists: {output}")
with rr.RecordingStream("wmx3-user-memory") as stream:
    stream.save(output)
    columns = []
    for mode in MODES:
        with (source / f"{mode}-{run}.csv").open(encoding="utf-8", newline="") as f:
            rows = list(csv.DictReader(f))
        for name, color in (("newest", (200, 120, 40)), ("mixed", (200, 50, 70))):
            stream.log(f"{mode}/{name}", rr.SeriesPoints(markers="circle", marker_sizes=2, colors=color) if name == "mixed"
                       else rr.SeriesLines(colors=color), static=True)
        for r in rows:
            stream.set_time("time", duration=float(r["time_us"]) / 1e6)
            stream.log(f"{mode}/newest", rr.Scalars(int(r["newest"])))
            stream.log(f"{mode}/mixed", rr.Scalars(int(r["newest"] != r["oldest"])))
        view = lambda name, title, **more: rrb.TimeSeriesView(
            origin=f"{mode}/{name}", name=title,
            axis_x=rrb.TimeAxis(view_range=rr.TimeRange(
                rr.TimeRangeBoundary.absolute(seconds=0), rr.TimeRangeBoundary.absolute(seconds=0.5))), **more)
        columns.append(rrb.Vertical(view("newest", f"{mode}: number read"),
                                    view("mixed", "mixed (1 = old and new)", axis_y=rrb.ScalarAxis(range=(-0.1, 1.1)))))
    stream.send_blueprint(rrb.Blueprint(rrb.Horizontal(*columns), collapse_panels=True))
