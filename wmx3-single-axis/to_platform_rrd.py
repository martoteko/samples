"""Overlay Windows and Linux simulation CSVs using rerun-sdk==0.47.0.

Usage: python to_platform_rrd.py <Windows directory> <Linux directory> <new RRD>
The Windows directory holds position.csv, wait.csv and trigger.csv.
The Linux directory holds position-1.csv, wait-1.csv and trigger-1.csv.
"""
import argparse
import csv
from pathlib import Path

import numpy as np
import rerun as rr
import rerun.blueprint as bp

MODES = (
    ("position", "One-way"),
    ("wait", "Wait"),
    ("trigger", "Trigger"),
)
# Windows is a wide band and Linux a thin line, so both stay visible when equal.
# The Viewer draws series in entity path order, hence the numeric prefixes.
PLATFORMS = (
    ("1_windows", "Windows", [42, 167, 224], 7.0),
    ("2_linux", "Linux", [240, 112, 30], 2.0),
)
DETAIL = {0: "Idle", 200: "Pos", 201: "Pos_OverrideSetup", 202: "Pos_WaitingForTrigger", 700: "Stop"}


def load(path):
    with path.open(newline="", encoding="utf-8") as source:
        rows = list(csv.DictReader(source))
    cycles = np.array([int(row["cycle"]) for row in rows])
    if len(cycles) < 2 or not np.all(np.diff(cycles) == 1):
        raise ValueError(f"{path}: empty or discontinuous engine trace")
    if {float(row["cycle_ms"]) for row in rows} != {1.0}:
        raise ValueError(f"{path}: expected a 1 ms cycle")
    velocity = np.array([float(row["velocity"]) for row in rows])
    moving = np.flatnonzero(velocity > 0)
    if not len(moving):
        raise ValueError(f"{path}: no outbound movement")
    return {
        "cycle": cycles,
        "offset": cycles - cycles[moving[0]],
        "position": np.array([float(row["command"]) for row in rows]),
        "velocity": velocity,
        "detail": np.array([int(row["detail_op_state"]) for row in rows]),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("windows", type=Path)
    parser.add_argument("linux", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    if args.output.exists():
        parser.error("Output already exists")

    rr.init("WMX3 simulation on Windows and Linux")
    rr.save(args.output)
    axis = bp.TimeAxis(link="LinkToGlobal")
    # Keep each legend in a corner that the traces do not cross.
    top = bp.PlotLegend(corner=bp.Corner2D.RightTop)
    bottom = bp.PlotLegend(corner=bp.Corner2D.RightBottom)
    # Fixed symmetric range: autoscaling an all-zero difference hides its scale.
    flat = bp.ScalarAxis(range=(-1.0, 1.0))
    rr.send_blueprint(bp.Blueprint(
        bp.Horizontal(*[
            bp.Vertical(
                bp.TimeSeriesView(name=f"Position: {title}", origin=f"/{mode}/position", axis_x=axis,
                                  plot_legend=bottom if mode == "position" else top),
                bp.TimeSeriesView(name=f"Velocity: {title}", origin=f"/{mode}/velocity", axis_x=axis,
                                  plot_legend=top if mode == "position" else bottom),
                bp.TimeSeriesView(name=f"Difference: {title}", origin=f"/{mode}/difference",
                                  axis_x=axis, axis_y=flat, plot_legend=bottom),
                bp.StateTimelineView(name=f"State: {title}", origin=f"/{mode}/state", time_view=axis),
                row_shares=[3, 3, 3, 3],
            )
            for mode, title in MODES
        ]),
        bp.TimePanel(timeline="since_outbound_start", state="collapsed"),
        collapse_panels=True,
    ))

    for mode, _ in MODES:
        traces = {
            "1_windows": load(args.windows / f"{mode}.csv"),
            "2_linux": load(args.linux / f"{mode}-1.csv"),
        }
        for key, label, color, width in PLATFORMS:
            trace = traces[key]

            def indexes(indices):
                return [
                    rr.TimeColumn("since_outbound_start", duration=trace["offset"][indices] / 1000),
                    rr.TimeColumn("cycle_counter", sequence=trace["cycle"][indices]),
                ]

            for field in ("position", "velocity"):
                entity = f"{mode}/{field}/{key}"
                rr.log(entity, rr.SeriesLines(names=label, colors=color, widths=width), static=True)
                rr.send_columns(entity, indexes=indexes(slice(None)),
                                columns=rr.Scalars.columns(scalars=trace[field]))
            detail = trace["detail"]
            transitions = np.r_[0, np.flatnonzero(np.diff(detail)) + 1]
            rr.send_columns(f"{mode}/state/{key}", indexes=indexes(transitions),
                            columns=rr.StateChange.columns(state=[
                                f"{DETAIL.get(value, 'Unknown')} ({value})" for value in detail[transitions]
                            ]))

        windows, linux = traces["1_windows"], traces["2_linux"]
        offsets, left, right = np.intersect1d(windows["offset"], linux["offset"], return_indices=True)
        for field, color, width in (("position", [120, 190, 90], 7.0), ("velocity", [200, 90, 200], 2.0)):
            difference = linux[field][right] - windows[field][left]
            entity = f"{mode}/difference/{field}"
            rr.log(entity, rr.SeriesLines(names=f"{field} difference", colors=color, widths=width), static=True)
            rr.send_columns(entity, indexes=[rr.TimeColumn("since_outbound_start", duration=offsets / 1000)],
                            columns=rr.Scalars.columns(scalars=difference))
            print(f"{mode}: max |{field} difference| = {np.abs(difference).max():g} "
                  f"over cycles {offsets[0]}..{offsets[-1]}")
    rr.get_global_data_recording().flush()


if __name__ == "__main__":
    main()
