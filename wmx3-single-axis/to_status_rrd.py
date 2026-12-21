"""Convert the WMX3 position status CSV with rerun-sdk==0.47.0."""
import argparse
import csv
from pathlib import Path

import numpy as np
import rerun as rr
import rerun.blueprint as bp


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    with args.csv.open(newline="", encoding="utf-8") as source:
        rows = list(csv.DictReader(source))
    cycles = np.array([int(row["cycle"]) for row in rows])
    period = float(rows[0]["cycle_ms"])
    if not np.all(np.diff(cycles) == 1) or any(float(row["cycle_ms"]) != period for row in rows):
        raise ValueError("Expected a continuous, fixed-period trace")
    start = next(int(row["cycle"]) for row in rows if float(row["velocity"]) > 0)
    seconds = (cycles - start) * period / 1000

    def indexes(indices):
        return [
            rr.TimeColumn("since_outbound_start", duration=seconds[indices]),
            rr.TimeColumn("cycle_counter", sequence=cycles[indices]),
        ]

    rr.init("WMX3 position completion")
    rr.save(args.output)
    for field, label, color in (
        ("command", "Command position", [240, 112, 30]),
        ("feedback", "Feedback position", [42, 167, 224]),
    ):
        rr.log(f"position/{field}", rr.SeriesLines(names=label, colors=color), static=True)
        rr.send_columns(f"position/{field}", indexes=indexes(slice(None)),
                        columns=rr.Scalars.columns(scalars=[float(row[field]) for row in rows]))
    for field, lane, labels in (
        ("op_state", "01_OpState", {0: "Idle", 1: "Pos"}),
        ("in_pos", "02_InPos", {0: "Off", 1: "On"}),
        ("distribution_end", "03_CmdDistributionEnd", {0: "Off", 1: "On"}),
        ("pos_set", "04_PosSet", {0: "Off", 1: "On"}),
        ("delayed_pos_set", "05_DelayedPosSet", {0: "Off", 1: "On"}),
    ):
        values = np.array([int(row[field]) for row in rows])
        changes = np.r_[0, np.flatnonzero(np.diff(values)) + 1, len(rows) - 1]
        changes = np.unique(changes)
        rr.send_columns(f"status/{lane}", indexes=indexes(changes),
                        columns=rr.StateChange.columns(
                            state=[labels.get(value, str(value)) for value in values[changes]]
                        ))
    axis = bp.TimeAxis(link="LinkToGlobal")
    rr.send_blueprint(bp.Blueprint(
        bp.Vertical(
            bp.TimeSeriesView(name="Position", origin="/position", axis_x=axis),
            bp.StateTimelineView(name="Position completion flags", origin="/status", time_view=axis),
            row_shares=[3, 2],
        ),
        bp.TimePanel(timeline="since_outbound_start"),
    ))
    rr.get_global_data_recording().flush()


if __name__ == "__main__":
    main()
