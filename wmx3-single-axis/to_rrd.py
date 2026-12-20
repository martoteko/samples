"""Convert three WMX3 simulation CSVs using rerun-sdk==0.27.2."""
import argparse
import csv
from pathlib import Path

import numpy as np
import rerun as rr
import rerun.blueprint as bp


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path, help="Contains position.csv, wait.csv and trigger.csv")
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    if args.output.exists():
        parser.error("Output already exists")

    rr.init("WMX3 single-axis simulation")
    rr.save(args.output)
    rr.send_blueprint(bp.Blueprint(bp.Horizontal(*[
        bp.Vertical(*[
            bp.TimeSeriesView(name=signal.capitalize(), origin=f"/{mode}/{signal}")
            for signal in ("position", "velocity", "idle")
        ], name=title)
        for mode, title in (("position", "Positioning"), ("wait", "Wait"), ("trigger", "AxisIdle trigger"))
    ])))

    for mode in ("position", "wait", "trigger"):
        with (args.directory / f"{mode}.csv").open(newline="", encoding="utf-8") as source:
            rows = list(csv.DictReader(source))
        cycles = np.array([int(row["cycle"]) for row in rows])
        if len(cycles) < 2 or not np.all(np.diff(cycles) == 1):
            raise ValueError(f"{mode}: empty or discontinuous engine trace")
        velocity = np.array([float(row["velocity"]) for row in rows])
        first_motion = np.flatnonzero(velocity > 0.001)[0]
        cycle_ms = float(rows[0]["cycle_ms"])
        time = rr.TimeColumn("since_outbound_start", duration=(cycles - cycles[first_motion]) * cycle_ms / 1000)
        for field, path, color in (
            ("command", "position/command", [240, 112, 30]),
            ("feedback", "position/feedback", [42, 167, 224]),
            ("velocity", "velocity/command", [240, 112, 30]),
            ("idle", "idle/state", [90, 186, 90]),
        ):
            entity = f"{mode}/{path}"
            rr.log(entity, rr.SeriesLines(names=field, colors=color), static=True)
            rr.send_columns(entity, indexes=[time], columns=rr.Scalars.columns(
                scalars=[float(row[field]) for row in rows]
            ))
        reverse = np.flatnonzero(velocity < -0.001)
        if len(reverse):
            last_out = np.flatnonzero(velocity[:reverse[0]] > 0.001)[-1]
            print(f"{mode}: {(cycles[reverse[0]] - cycles[last_out]) * cycle_ms:g} ms between moving samples")
    rr.get_global_data_recording().flush()


if __name__ == "__main__":
    main()
