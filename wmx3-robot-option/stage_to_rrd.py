"""Turn the moves of the arm and the XY stage (robot.cpp, modes stage-...) into a Rerun recording.

Usage: python stage_to_rrd.py <directory with the CSV files> <movensys-manipulator directory> <new RRD file> [cam]
With "cam", the recording shows cam-follow-back.csv, otherwise the event and the spline.
The 3D model is in https://github.com/movensys/movensys-manipulator (MIT License).
"""
import sys
from pathlib import Path

import numpy as np
import rerun as rr
import rerun.blueprint as rrb

from stage import distances, read, starts
from model import log_arm  # In ../wmx3-r2/arm, which measure.py adds to the path.

RUNS = {  # File: color, width, name
    "stage-event-stop": ((240, 150, 40), 5, "Event, stopped after 1 s"),
    "stage-event": ((200, 40, 60), 2, "Event"),
    "stage-spline": ((30, 150, 80), 2, "One spline"),
}
CAM = {"cam-follow-back": ((30, 150, 80), 2, "Electronic cam")}
STEP = 20  # [ms] between two frames


def main(source, model, output, cam=False):
    runs, arm, title = (CAM, "cam-follow-back", "The arm follows the stage") if cam else (RUNS, "stage-spline", "Arm and stage, one spline")
    if output.exists():
        raise SystemExit(f"Output exists: {output}")
    with rr.RecordingStream("wmx3_robot_stage") as stream:
        stream.save(output)
        stream.log("cell", rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)
        for name, (color, width, label) in runs.items():
            angles, stage = read(source / f"{name}.csv")
            first = starts(angles)[0]
            away, hand = distances(angles, stage)
            seconds = (np.arange(len(angles)) - first) / 1000
            keep = slice(max(first - 100, 0), first + (5000 if cam else 2100))
            stream.log(f"apart/{name}", rr.SeriesLines(colors=color, names=label, widths=width), static=True)
            stream.send_columns(f"apart/{name}", indexes=[rr.TimeColumn("time", duration=seconds[keep])], columns=rr.Scalars.columns(scalars=away[keep]))
            if name != arm:
                continue
            frames = np.arange(keep.start, min(keep.stop, len(angles)), STEP)
            log_arm(stream, model, seconds[frames], np.radians(angles[frames]), "cell")
            stream.log("position/hand", rr.SeriesLines(colors=color, names="Hand", widths=4), static=True)
            stream.log("position/stage", rr.SeriesLines(colors=(40, 40, 40), names="Stage", widths=1.5), static=True)
            for path, values in (("hand", hand[:, 1] - hand[0, 1]), ("stage", stage[:, 1] - stage[0, 1])):
                stream.send_columns(f"position/{path}", indexes=[rr.TimeColumn("time", duration=seconds[frames])], columns=rr.Scalars.columns(scalars=values[frames]))
            stream.log("cell/stage/plate", rr.Boxes3D(half_sizes=[0.09, 0.09, 0.008], centers=[0, 0, -0.03], colors=(120, 130, 145), fill_mode="solid"), static=True)
            stream.log("cell/stage/mark", rr.LineStrips3D([[[-0.07, 0, -0.021], [0.07, 0, -0.021]], [[0, -0.07, -0.021], [0, 0.07, -0.021]]], colors=(250, 200, 40), radii=0.002), static=True)
            for i in frames:
                stream.set_time("time", duration=seconds[i])
                place = hand[0] + stage[i] - stage[0]
                stream.log("cell/stage", rr.Transform3D(translation=[place[0] / 1000, place[1] / 1000, 0.25]))
        rails = [[[x, -0.27, 0.205], [x, 0.27, 0.205]] for x in (0.35, 0.45)]
        stream.log("cell/rails", rr.LineStrips3D(rails, colors=(170, 175, 185), radii=0.006), static=True)
        stream.send_blueprint(rrb.Blueprint(
            rrb.Horizontal(
                rrb.Spatial3DView(origin="cell", name=title, line_grid=rrb.LineGrid3D(spacing=0.1),
                                  eye_controls=rrb.EyeControls3D(position=(1.15, 0.45, 0.75), look_target=(0.25, 0.0, 0.22), eye_up=(0, 0, 1))),
                rrb.Vertical(
                    rrb.TimeSeriesView(origin="apart", name="Distance between the hand and its mark [mm]", plot_legend=rrb.PlotLegend(rrb.Corner2D.RightTop), axis_y=rrb.ScalarAxis(range=(-0.01, 0.35))),
                    rrb.TimeSeriesView(origin="position", name="Position along Y from the start [mm]", plot_legend=rrb.PlotLegend(rrb.Corner2D.RightTop)))),
            rrb.TimePanel(state="collapsed", loop_mode="all"), rrb.BlueprintPanel(state="collapsed"), rrb.SelectionPanel(state="collapsed")))


if __name__ == "__main__":
    if len(sys.argv) not in (4, 5) or sys.argv[4:] not in ([], ["cam"]):
        raise SystemExit(__doc__)
    main(*map(Path, sys.argv[1:4]), cam=len(sys.argv) == 5)
