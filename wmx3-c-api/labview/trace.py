"""Extract the outbound move from a successful lv_check log. rerun-sdk==0.47.0"""
import csv
from pathlib import Path
import sys
import rerun as rr
import rerun.blueprint as bp

lines = Path(sys.argv[1]).read_text().splitlines()
if "PASS Simulation" not in lines:
    raise ValueError("Missing successful run")
rows = []
for line in lines[lines.index("MOVE") + 1:lines.index("STOP TEST")]:
    if line.startswith("LV,"):
        _, t, state, pos, vel = line.split(",")
        rows.append((int(t), int(state), float(pos), float(vel)))
if not rows or rows[-1][1] != 3 or any(b[0] <= a[0] for a, b in zip(rows, rows[1:])):
    raise ValueError("Incomplete move or nonmonotonic time")
folder = Path(sys.argv[2])
folder.mkdir(parents=True, exist_ok=True)
with (folder / "poll.csv").open("x", newline="") as f:
    writer = csv.writer(f, lineterminator="\n")
    writer.writerow(["elapsed_ms", "state", "actual_position", "actual_velocity"])
    writer.writerows(rows)
rr.init("wmx3_labview_adapter")
rr.save(str(folder / "poll.rrd"))
rr.send_blueprint(bp.Vertical(*[bp.TimeSeriesView(origin="/" + k)
                               for k in ("position", "velocity", "state")]))
for t, state, pos, vel in rows:
    rr.set_time("elapsed", duration=t / 1000)
    for key, value in [("position", pos), ("velocity", vel), ("state", state)]:
        rr.log(key, rr.Scalars(value))
