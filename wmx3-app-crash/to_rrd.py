"""Combine one CSV file per mode into a Rerun recording.

Usage: python to_rrd.py <case> <directory with CSV files> <run> <new RRD file>
"""
import csv
import sys
from pathlib import Path

import rerun as rr
import rerun.blueprint as rrb

# case: modes, seconds around the end of the application, positions, show silent_ms
CASES = {
    "app-crash": (["no-event-kill", "close-event-kill", "timeout-event-kill", "timeout-event-hang"], (-1.2, 3.4), (0, 2100), True),
    "app-crash-stop": (["catch-throw", "process-kill", "process-hang", "monitor-lost"], (-0.1, 0.3), (440, 600), False),
}

if len(sys.argv) != 5 or sys.argv[1] not in CASES:
    raise SystemExit(__doc__)
modes, times, positions, silence = CASES[sys.argv[1]]
source, run, output = Path(sys.argv[2]), sys.argv[3], Path(sys.argv[4])
if output.exists():
    raise SystemExit(f"Output exists: {output}")
with rr.RecordingStream(f"wmx3-{sys.argv[1]}") as stream:
    stream.save(output)
    columns = []
    for mode in modes:
        with (source / f"{mode}-{run}.csv").open(encoding="utf-8", newline="") as f:
            rows = list(csv.DictReader(f))
        end = next(int(r["cycle"]) for r in rows if r["event"])  # t = 0: the application ends.
        for r in rows:
            seconds = (int(r["cycle"]) - end) * float(r["cycle_ms"]) / 1000
            if not times[0] <= seconds <= max(times[1], 3.4):
                continue
            stream.set_time("time", duration=seconds)
            stream.log(f"{mode}/command", rr.Scalars(float(r["axis0_command"])))
            stream.log(f"{mode}/velocity", rr.Scalars(float(r["axis0_velocity"])))
            if silence and r["silent_ms"]:
                stream.log(f"{mode}/silent_ms", rr.Scalars(int(r["silent_ms"])))
        view = lambda name, title, low, high: rrb.TimeSeriesView(
            origin=f"{mode}/{name}", name=title, axis_y=rrb.ScalarAxis(range=(low, high)),
            axis_x=rrb.TimeAxis(view_range=rr.TimeRange(
                rr.TimeRangeBoundary.absolute(seconds=times[0]), rr.TimeRangeBoundary.absolute(seconds=times[1]))))
        views = [view("command", f"{mode}: position", *positions), view("velocity", "velocity", 0, 550)]
        if silence:
            views.append(view("silent_ms", "silent_ms", 0, 1100))
        columns.append(rrb.Vertical(*views))
    stream.send_blueprint(rrb.Blueprint(rrb.Horizontal(*columns), collapse_panels=True))
