"""Turn the CSV files of robot.cpp into a Rerun recording with a 3D model of the arm.

Usage: python to_rrd.py <directory with joints.csv, line.csv, line-s.csv and points.csv> <movensys-manipulator directory> <new RRD file>
The 3D model is in https://github.com/movensys/movensys-manipulator (MIT License).
"""
import sys
from pathlib import Path

import numpy as np
import rerun as rr
import rerun.blueprint as rrb

from measure import A, B, read
from model import log_arm  # In ../wmx3-r2/arm, which measure.py adds to the path.

RUNS = {
    "joints": ((240, 120, 20), "Only the joint angles of B"),
    "line": ((30, 120, 240), "Line motion, trapezoidal"),
    "line-s": ((40, 160, 90), "Line motion, S-curve"),
    "points": ((170, 90, 190), "31 points"),
}
GRAY = (110, 115, 125)
STEP = 20  # [ms] between two frames of the arm


def series(stream, path, color, name, seconds, values):
    stream.log(path, rr.SeriesLines(colors=color, names=name, widths=2), static=True)
    stream.send_columns(path, indexes=[rr.TimeColumn("time", duration=seconds)], columns=rr.Scalars.columns(scalars=values))


def main(source, model, output):
    if output.exists():
        raise SystemExit(f"Output exists: {output}")
    runs = {name: read(source / f"{name}.csv") for name in RUNS}
    with rr.RecordingStream("wmx3_robot_option_line") as stream:
        stream.save(output)
        stream.log("cell", rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)
        stream.log("cell/points", rr.Points3D(np.array([A, B]) / 1000, radii=0.012, colors=GRAY, labels=["A", "B"], show_labels=True), static=True)
        direction = (B - A) / np.linalg.norm(B - A)
        longest = max(seconds[-1] for seconds, *_ in runs.values())
        for name, (color, label) in RUNS.items():
            seconds, angles, tips, _ = runs[name]
            away = np.linalg.norm((tips - A) - np.outer((tips - A) @ direction, direction), axis=1)
            speed = np.r_[0, np.linalg.norm(np.diff(tips, axis=0), axis=1)] * 1000
            acceleration = np.r_[0, 0, np.diff(angles[:, 0], 2)] * 1e6
            pick = np.arange(0, len(seconds), 4)
            series(stream, f"away/{name}", color, label, seconds[pick], away[pick])
            series(stream, f"speed/{name}", color, label, seconds[pick], speed[pick])
            series(stream, f"acceleration/{name}", color, label, seconds[pick], acceleration[pick])
            if name == "line":  # The arm in 3D.
                frames = np.arange(0, len(seconds), STEP)
                log_arm(stream, model, seconds[frames], np.radians(angles[frames]), "cell")
            if name in ("joints", "line"):
                for t in np.arange(seconds[0], longest, STEP / 1000):
                    i = min(np.searchsorted(seconds, t), len(seconds) - 1)
                    stream.set_time("time", duration=t)
                    stream.log(f"cell/path/{name}", rr.LineStrips3D([tips[:i + 1:STEP] / 1000 if i >= STEP else tips[[0, 0]] / 1000], colors=color, radii=0.004))
                    stream.log(f"cell/now/{name}", rr.Points3D([tips[i] / 1000], colors=color, radii=0.011))
        grid = rrb.LineGrid3D(spacing=0.1)
        hidden = rrb.PlotLegend(visible=False)
        stream.send_blueprint(rrb.Blueprint(
            rrb.Horizontal(
                rrb.Spatial3DView(origin="cell", name="Orange: joint angles of B only. Blue: line motion", line_grid=grid,
                                  eye_controls=rrb.EyeControls3D(position=(1.0, 0.3, 0.72), look_target=(0.18, -0.03, 0.2), eye_up=(0, 0, 1))),
                rrb.Vertical(
                    rrb.TimeSeriesView(origin="away", name="Distance from the straight line [mm]", plot_legend=hidden),
                    rrb.TimeSeriesView(origin="speed", name="Speed of the flange [mm/s]", plot_legend=rrb.Corner2D.RightTop),
                    rrb.TimeSeriesView(origin="acceleration", name="Acceleration of joint 1 [deg/s²]", plot_legend=hidden),
                    row_shares=[2, 3, 3]),
                column_shares=[3, 3]),
            rrb.TimePanel(state="collapsed", loop_mode="all"), rrb.BlueprintPanel(state="collapsed"), rrb.SelectionPanel(state="collapsed")))


if __name__ == "__main__":
    if len(sys.argv) != 4:
        raise SystemExit(__doc__)
    main(*map(Path, sys.argv[1:]))
