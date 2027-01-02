"""Turn the moves around a corner (robot.cpp, modes corner-...) into a Rerun recording.

Usage: python corner_to_rrd.py <directory with the CSV files> <movensys-manipulator directory> <new RRD file>
The 3D model is in https://github.com/movensys/movensys-manipulator (MIT License).
"""
import sys
from pathlib import Path

import numpy as np
import rerun as rr
import rerun.blueprint as rrb

from corner import CORNER, END, START
from measure import read
from model import log_arm  # In ../wmx3-r2/arm, which measure.py adds to the path.

RUNS = {  # File: color, name
    "corner-wait": ((30, 120, 240), "Two lines"),
    "corner-3": ((235, 130, 20), "Spline, 3 points"),
    "corner-sharp": ((150, 90, 200), "Spline, a point every 10 mm"),
    "corner-ptp": ((215, 50, 60), "Two PTP moves, blended"),
    "corner-overlap-500": ((30, 150, 80), "Two lines, overlapped"),
}
ARM = "corner-overlap-500"
GRAY = (150, 155, 165)
STEP = 20  # [ms] between two frames


def above(points):
    """The view from above: X of the robot points up, Y points to the left [mm]."""
    return np.c_[-points[:, 1], -points[:, 0]]


def main(source, model, output):
    if output.exists():
        raise SystemExit(f"Output exists: {output}")
    with rr.RecordingStream("wmx3_robot_corner") as stream:
        stream.save(output)
        runs = {name: read(source / f"{name}.csv") for name in RUNS}
        longest = max(run[0][-1] for run in runs.values())
        goal = np.array([START, CORNER, END])
        stream.log("cell", rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)
        stream.log("cell/goal", rr.LineStrips3D([goal / 1000], colors=GRAY, radii=0.0015), static=True)
        stream.log("top/goal", rr.LineStrips2D([above(goal)], colors=GRAY, radii=0.25), static=True)
        for name, (color, label) in RUNS.items():
            seconds, angles, tips, _ = runs[name]
            speed = np.r_[0, np.linalg.norm(np.diff(tips, axis=0), axis=1)] * 1000
            pick = np.arange(0, len(seconds), 4)
            stream.log(f"speed/{name}", rr.SeriesLines(colors=color, names=label, widths=2), static=True)
            stream.send_columns(f"speed/{name}", indexes=[rr.TimeColumn("time", duration=seconds[pick])], columns=rr.Scalars.columns(scalars=speed[pick]))
            if name == ARM:
                frames = np.arange(0, len(seconds), STEP)
                log_arm(stream, model, seconds[frames], np.radians(angles[frames]), "cell")
            for t in np.arange(seconds[0], longest, STEP / 1000):
                i = min(np.searchsorted(seconds, t), len(seconds) - 1)
                path = tips[:i + 1:STEP // 2] if i >= STEP else tips[[0, 0]]
                stream.set_time("time", duration=t)
                stream.log(f"cell/path/{name}", rr.LineStrips3D([path / 1000], colors=color, radii=0.002))
                stream.log(f"cell/now/{name}", rr.Points3D([tips[i] / 1000], colors=color, radii=0.008))
                stream.log(f"top/path/{name}", rr.LineStrips2D([above(path)], colors=color, radii=0.5))
                stream.log(f"top/now/{name}", rr.Points2D(above(tips[[i]]), colors=color, radii=2))
        stream.send_blueprint(rrb.Blueprint(
            rrb.Horizontal(
                rrb.Spatial3DView(origin="cell", name="The arm follows the green path", line_grid=rrb.LineGrid3D(spacing=0.1),
                                  eye_controls=rrb.EyeControls3D(position=(0.95, 0.5, 0.75), look_target=(0.22, 0.0, 0.2), eye_up=(0, 0, 1))),
                rrb.Vertical(
                    rrb.Spatial2DView(origin="top", name="The corner from above [mm]", visual_bounds=rrb.VisualBounds2D(x_range=(-170, -30), y_range=(-445, -350))),
                    rrb.TimeSeriesView(origin="speed", name="Speed of the flange [mm/s]", plot_legend=rrb.PlotLegend(rrb.Corner2D.RightTop)),
                    row_shares=[1, 1]),
                column_shares=[1, 1]),
            rrb.TimePanel(state="collapsed", loop_mode="all"), rrb.BlueprintPanel(state="collapsed"), rrb.SelectionPanel(state="collapsed")))


if __name__ == "__main__":
    if len(sys.argv) != 4:
        raise SystemExit(__doc__)
    main(*map(Path, sys.argv[1:]))
