"""Turn three lines that stop on the way (robot.cpp, modes out@200, base@400, wrist@200) into a Rerun recording.

Usage: python limits_to_rrd.py <directory with the CSV files> <movensys-manipulator directory> <new RRD file>
It also needs out-200-range.csv. The 3D model is in https://github.com/movensys/movensys-manipulator (MIT License).
"""
import sys
from pathlib import Path

import numpy as np
import rerun as rr
import rerun.blueprint as rrb

from measure import read
from model import log_arm  # In ../wmx3-r2/arm, which measure.py adds to the path.

RED, BLUE, GREEN, ORANGE, GRAY = (215, 50, 60), (30, 120, 240), (40, 160, 90), (230, 130, 20), (110, 115, 125)
# File: color, name, joint that stops the line, end of the line [mm], position of the camera [m]
RUNS = {
    "out-200": (RED, "Out of reach, 200 mm/s", 3, (330, 900, 250), (1.5, 0.35, 0.85)),
    "base-400": (BLUE, "Close to the base, 400 mm/s", 1, (140, -300, 300), (0.85, 0.2, 0.75)),
    "wrist-200": (ORANGE, "Joints 4 and 6 in line, 200 mm/s", 4, (350, 30, 350), (0.95, -0.6, 0.65)),
}
STEP = 20  # [ms] between two frames of the arm


def series(stream, path, color, name, seconds, values):
    stream.log(path, rr.SeriesLines(colors=color, names=name, widths=2), static=True)
    stream.send_columns(path, indexes=[rr.TimeColumn("time", duration=seconds)], columns=rr.Scalars.columns(scalars=values))


def main(source, model, output):
    if output.exists():
        raise SystemExit(f"Output exists: {output}")
    with rr.RecordingStream("wmx3_robot_line_limit") as stream:
        stream.save(output)
        runs = {name: read(source / f"{name}.csv") for name in [*RUNS, "out-200-range"]}
        longest = max(run[0][-1] for run in runs.values())
        views = []
        for name, (seconds, angles, tips, _) in runs.items():
            ranged = name == "out-200-range"
            color, label, joint, end, camera = RUNS["out-200"] if ranged else RUNS[name]
            root = "out-200" if ranged else name
            if ranged:
                color, label = GREEN, "Out of reach, with a range of 480 mm"
            speed = np.r_[0, np.linalg.norm(np.diff(tips, axis=0), axis=1)] * 1000
            turning = np.r_[0, np.abs(np.diff(angles[:, joint - 1]))] * 1000
            # Hold the last value, so that every graph has the same length.
            pad = np.arange(seconds[-1] + 0.001, longest, 0.001)
            time = np.r_[seconds, pad]
            series(stream, f"speed/{name}", color, label, time, np.r_[speed, np.zeros(len(pad))])
            series(stream, f"joint/{name}", color, f"Joint {joint}", time, np.r_[turning, np.zeros(len(pad))])
            if not ranged:
                stream.log(root, rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)
                line = np.array([tips[0], end]) / 1000
                stream.log(f"{root}/line", rr.LineStrips3D([line], colors=GRAY, radii=0.0015), static=True)
                stream.log(f"{root}/end", rr.Points3D([line[1]], colors=GRAY, radii=0.014, labels=["goal"], show_labels=True), static=True)
                frames = np.arange(0, len(seconds), STEP)
                log_arm(stream, model, seconds[frames], np.radians(angles[frames]), root)
                views.append(rrb.Spatial3DView(origin=root, name=label, line_grid=rrb.LineGrid3D(spacing=0.1),
                                               eye_controls=rrb.EyeControls3D(position=camera, look_target=(0.15, line[:, 1].mean() * 0.6, 0.22), eye_up=(0, 0, 1))))
            for t in np.arange(seconds[0], longest, STEP / 1000):
                i = min(np.searchsorted(seconds, t), len(seconds) - 1)
                stream.set_time("time", duration=t)
                if not ranged:
                    stream.log(f"{root}/path", rr.LineStrips3D([tips[:i + 1:STEP] / 1000 if i >= STEP else tips[[0, 0]] / 1000], colors=color, radii=0.005))
                stream.log(f"{root}/now/{name}", rr.Points3D([tips[i] / 1000], colors=color, radii=0.013))
        legend = rrb.PlotLegend(rrb.Corner2D.RightTop)
        stream.send_blueprint(rrb.Blueprint(
            rrb.Vertical(
                rrb.Horizontal(*views),
                rrb.Horizontal(
                    rrb.TimeSeriesView(origin="speed", name="Speed of the flange [mm/s]. Green: with a range of 480 mm", plot_legend=rrb.PlotLegend(visible=False)),
                    rrb.TimeSeriesView(origin="joint", name="Speed of the joint that stops the line [deg/s]", plot_legend=legend)),
                row_shares=[3, 2]),
            rrb.TimePanel(state="collapsed", loop_mode="all"), rrb.BlueprintPanel(state="collapsed"), rrb.SelectionPanel(state="collapsed")))


if __name__ == "__main__":
    if len(sys.argv) != 4:
        raise SystemExit(__doc__)
    main(*map(Path, sys.argv[1:]))
