"""Convert the C++ simulation CSVs using rerun-sdk==0.47.0."""
import argparse
import csv
from pathlib import Path

import numpy as np
import rerun as rr
import rerun.blueprint as bp

import analysis_views as analysis

MODES = (
    ("position", "1. One-way positioning"),
    ("wait", "2. Round trip: app issues return after Wait"),
    ("trigger", "3. Round trip: engine starts AxisIdle return"),
)
STATES = {
    "OpState": ("op_state", {0: "Idle", 1: "Pos", 6: "Stop"}),
    "DetailOpState": ("detail_op_state", {
        0: "Idle", 200: "Pos", 201: "Pos_OverrideSetup",
        202: "Pos_WaitingForTrigger", 700: "Stop",
    }),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    if args.output.exists():
        parser.error("Output already exists")

    rr.init("WMX3 single-axis simulation")
    rr.save(args.output)
    notes = []
    for mode, _ in MODES:
        with (args.directory / f"{mode}.csv").open(newline="", encoding="utf-8") as source:
            rows = list(csv.DictReader(source))
        cycles = np.array([int(row["cycle"]) for row in rows])
        if len(cycles) < 2 or not np.all(np.diff(cycles) == 1):
            raise ValueError(f"{mode}: empty or discontinuous engine trace")
        velocity = np.array([float(row["velocity"]) for row in rows])
        outbound = np.flatnonzero(velocity > 0.001)
        if not len(outbound):
            raise ValueError(f"{mode}: no outbound movement")
        cycle_ms = float(rows[0]["cycle_ms"])
        seconds = (cycles - cycles[outbound[0]]) * cycle_ms / 1000

        def indexes(indices):
            return [
                rr.TimeColumn("since_outbound_start", duration=seconds[indices]),
                rr.TimeColumn("cycle_counter", sequence=cycles[indices]),
            ]

        for field, path, label, color in (
            ("command", "position/command", "Command position", [240, 112, 30]),
            ("feedback", "position/feedback", "Feedback position", [42, 167, 224]),
            ("velocity", "velocity/command", "Command velocity", [240, 112, 30]),
        ):
            entity = f"{mode}/{path}"
            rr.log(entity, rr.SeriesLines(names=label, colors=color), static=True)
            rr.send_columns(entity, indexes=indexes(slice(None)), columns=rr.Scalars.columns(
                scalars=[float(row[field]) for row in rows]
            ))
        error = np.array([float(row["command"]) - float(row["feedback"]) for row in rows])
        rr.send_columns(f"{mode}/error", indexes=indexes(slice(None)), columns=rr.Scalars.columns(scalars=error))
        notes.append(analysis.summary(mode, cycle_ms, error))
        for lane, (field, labels) in STATES.items():
            values = np.array([int(row[field]) for row in rows])
            transitions = np.r_[0, np.flatnonzero(np.diff(values)) + 1]
            rr.send_columns(f"{mode}/state/{lane}", indexes=indexes(transitions),
                            columns=rr.StateChange.columns(state=[
                                f"{labels.get(value, 'Unknown')} ({value})" for value in values[transitions]
                            ]))
        reverse = np.flatnonzero(velocity < -0.001)
        if len(reverse):
            last_out = outbound[outbound < reverse[0]][-1]
            print(f"{mode}: {(cycles[reverse[0]] - cycles[last_out]) * cycle_ms:g} ms between moving samples")
    axis = bp.TimeAxis(link="LinkToGlobal")
    plots = bp.Horizontal(*[
        bp.Vertical(
            bp.TimeSeriesView(name=f"{title} | Position", origin=f"/{mode}/position", axis_x=axis),
            bp.TimeSeriesView(name=f"{title} | Command velocity", origin=f"/{mode}/velocity", axis_x=axis),
            bp.TimeSeriesView(name=f"{title} | Command − feedback", origin=f"/{mode}/error", axis_x=axis),
            bp.StateTimelineView(name=f"{title} | Axis states", origin=f"/{mode}/state", time_view=axis),
        )
        for mode, title in MODES
    ], name="Motion")
    rr.send_blueprint(bp.Blueprint(
        analysis.with_summary(plots, notes, "Command minus feedback over the full CSV"),
        bp.TimePanel(timeline="since_outbound_start"),
    ))

    rr.get_global_data_recording().flush()


if __name__ == "__main__":
    main()
