"""Convert the optional all_apis.c trace (rerun-sdk==0.47.0)."""
import csv
import sys

import rerun as rr
import rerun.blueprint as rrb

with open(sys.argv[1], newline="") as stream:
    rows = list(csv.DictReader(stream))
cycles = [int(row["cycle"]) for row in rows]
if not cycles or cycles != list(range(cycles[0], cycles[0] + len(rows))):
    raise ValueError("Empty trace or missing cycle")
period = float(rows[0]["cycle_ms"])
if period <= 0:
    raise ValueError("Expected a positive cycle time")

rr.init("wmx3_bindings")
rr.save(sys.argv[2])
rr.send_blueprint(rrb.Vertical(
    rrb.TimeSeriesView(origin="/position"),
    rrb.TimeSeriesView(origin="/velocity"),
))
for cycle, row in zip(cycles, rows):
    rr.set_time("elapsed", duration=(cycle - cycles[0]) * period / 1000)
    rr.set_time("cycle_counter", sequence=cycle)
    for quantity in ("position", "velocity"):
        for source in ("command", "actual"):
            rr.log(f"{quantity}/{source}", rr.Scalars(float(row[f"{source}_{quantity}"])))
