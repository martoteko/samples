"""Convert paired.csv and coordinated.csv with rerun-sdk==0.47.0."""
import argparse
import csv
from pathlib import Path

import numpy as np
import rerun as rr
import rerun.blueprint as bp


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    if args.output.exists():
        parser.error("Output already exists")
    rr.init("WMX3 two-axis start and arrival")
    rr.save(args.output)
    modes = (("paired", "StartPos"), ("coordinated", "StartCoordinatedPos"))
    for mode, _ in modes:
        with (args.directory / f"{mode}.csv").open(newline="", encoding="utf-8") as source:
            rows = list(csv.DictReader(source))
        cycles = np.array([int(row["cycle"]) for row in rows])
        periods = np.array([float(row["cycle_ms"]) for row in rows])
        if len(cycles) < 2 or not np.all(np.diff(cycles) == 1) or not np.all(periods == periods[0]):
            raise ValueError(f"{mode}: expected a continuous, fixed-period log")
        start = next(int(row["cycle"]) for row in rows if float(row["velocity"]) > 0)
        seconds = (cycles - start) * periods[0] / 1000

        def indexes(selection):
            return [
                rr.TimeColumn("since_axis0_start", duration=seconds[selection]),
                rr.TimeColumn("cycle_counter", sequence=cycles[selection]),
            ]

        for axis, prefix, color in ((0, "", [240, 112, 30]), (1, "axis1_", [42, 167, 224])):
            for field, group in (("command", "position"), ("feedback", "position"), ("velocity", "velocity")):
                path = f"{mode}/{group}/axis{axis}_{field}"
                rr.log(path, rr.SeriesLines(names=f"Axis {axis} {field}", colors=color), static=True)
                rr.send_columns(path, indexes=indexes(slice(None)), columns=rr.Scalars.columns(
                    scalars=[float(row[prefix + field]) for row in rows]
                ))
            states = np.array([int(row[prefix + "op_state"]) for row in rows])
            changes = np.unique(np.r_[0, np.flatnonzero(np.diff(states)) + 1, len(rows) - 1])
            names = {0: "Idle", 1: "Pos"}
            rr.send_columns(f"{mode}/state/axis{axis}", indexes=indexes(changes),
                            columns=rr.StateChange.columns(state=[names.get(v, str(v)) for v in states[changes]]))

    axis = bp.TimeAxis(link="LinkToGlobal")
    rr.send_blueprint(bp.Blueprint(
        bp.Horizontal(*[
            bp.Vertical(
                bp.TimeSeriesView(name=f"{title} | Position", origin=f"/{mode}/position", axis_x=axis, axis_y=bp.ScalarAxis(range=[-25, 1050])),
                bp.TimeSeriesView(name=f"{title} | Command velocity", origin=f"/{mode}/velocity", axis_x=axis, axis_y=bp.ScalarAxis(range=[-100, 4200])),
                bp.StateTimelineView(name=f"{title} | OpState", origin=f"/{mode}/state", time_view=axis),
            ) for mode, title in modes
        ]),
        bp.TimePanel(timeline="since_axis0_start"),
    ))
    rr.get_global_data_recording().flush()


if __name__ == "__main__":
    main()
