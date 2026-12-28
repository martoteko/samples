"""Convert corner-stop.csv and corner-blend.csv with rerun-sdk==0.47.0."""
import argparse
import csv
from pathlib import Path

import numpy as np
import rerun as rr
import rerun.blueprint as bp

import analysis_views as analysis


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    if args.output.exists():
        parser.error("Output already exists")
    rr.init("WMX3 L-shaped path: stop and blend")
    rr.save(args.output)
    notes = []
    modes = (("corner-stop", "Sharp corner"), ("corner-blend", "Rounded corner"))
    for mode, _ in modes:
        with (args.directory / f"{mode}.csv").open(newline="", encoding="utf-8") as source:
            rows = list(csv.DictReader(source))
        cycles = np.array([int(row["cycle"]) for row in rows])
        periods = np.array([float(row["cycle_ms"]) for row in rows])
        if len(cycles) < 2 or not np.all(np.diff(cycles) == 1) or periods[0] <= 0 or not np.all(periods == periods[0]):
            raise ValueError(f"{mode}: expected a continuous, fixed-period log")
        xy = {}
        for field in ("command", "feedback"):
            xy[field] = np.array([[float(row[field]), float(row[f"axis1_{field}"])] for row in rows])
        for path, points, color, radius in (
            ("reference", [[0, 0], [1000, 0], [1000, 500]], [155, 155, 155], 1),
            ("feedback", xy["feedback"], [42, 167, 224], 2),
            ("command", xy["command"], [240, 112, 30], 1),
        ):
            # Screen Y increases downward in a 2D view.
            strip = np.asarray(points) * [1, -1]
            rr.log(f"{mode}/xy/{path}", rr.LineStrips2D([strip], colors=color, radii=rr.Radius.ui_points(radius)), static=True)
        vx = np.array([float(row["velocity"]) for row in rows])
        vy = np.array([float(row["axis1_velocity"]) for row in rows])
        start = np.flatnonzero(vx > 0)[0]
        end = np.flatnonzero((np.arange(len(rows)) > start) & (np.array([int(row["op_state"]) for row in rows]) == 0))[0]
        window = slice(max(0, start - 10), end + 31)
        indexes = [
            rr.TimeColumn("since_axis0_start", duration=(cycles[window] - cycles[start]) * periods[0] / 1000),
            rr.TimeColumn("cycle_counter", sequence=cycles[window]),
        ]
        analysis.log_positions(mode, xy, window, indexes)
        error = np.linalg.norm(xy["command"][window] - xy["feedback"][window], axis=1)
        notes.append(analysis.summary(mode, periods[0], error))
        for path, label, values, color in (
            ("x", "Axis 0", vx, [240, 112, 30]),
            ("y", "Axis 1", vy, [42, 167, 224]),
            ("norm", "Vector speed", np.hypot(vx, vy), [160, 107, 235]),
        ):
            entity = f"{mode}/speed/{path}"
            rr.log(entity, rr.SeriesLines(names=label, colors=color), static=True)
            rr.send_columns(entity, indexes=indexes, columns=rr.Scalars.columns(scalars=values[window]))
        closest = np.argmin(np.linalg.norm(xy["command"] - [1000, 0], axis=1))
        deviation = np.linalg.norm(xy["command"][closest] - [1000, 0])
        speeds = np.hypot(vx, vy)
        print(f"{mode}: {(cycles[end] - cycles[start]) * periods[0]:g} ms; "
              f"closest approach {deviation:.2f} at {speeds[closest]:.2f} units/s; "
              f"peak {speeds.max():.2f} units/s")

    time_axis = bp.TimeAxis(link="LinkToGlobal")
    plots = bp.Horizontal(*[
        bp.Vertical(
            bp.Spatial2DView(name=f"{title} | XY (orange: command, blue: feedback, gray: reference)",
                             origin=f"/{mode}/xy", visual_bounds=bp.VisualBounds2D(
                                 x_range=[-35, 1035], y_range=[-535, 35])),
            bp.TimeSeriesView(name=f"{title} | Command speed", origin=f"/{mode}/speed",
                              axis_x=time_axis, axis_y=bp.ScalarAxis(range=[-100, 5100])),
        ) for mode, title in modes
    ], name="Motion")
    rr.send_blueprint(bp.Blueprint(
        analysis.with_summary(plots, notes, "XY distance between command and feedback over the displayed speed interval"),
        bp.TimePanel(timeline="since_axis0_start"),
    ))
    rr.get_global_data_recording().flush()


if __name__ == "__main__":
    main()
