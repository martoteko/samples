"""Turn a CSV file of record_joints.py into a Rerun recording with a 3D model of the arm.

Usage: python arm_to_rrd.py <CSV file> <movensys-manipulator directory> <new RRD file>
The 3D model is in https://github.com/movensys/movensys-manipulator (MIT License).
"""
import sys
from pathlib import Path

import numpy as np
import rerun as rr
import rerun.blueprint as rrb

from kinematics import flange
from model import log_arm, read, split

A, B = np.array([0.33, 0.25, 0.25]), np.array([0.33, -0.30, 0.25])
ORANGE, BLUE, GRAY = (240, 120, 20), (30, 120, 240), (150, 150, 150)
COLORS = [(230, 90, 60), (240, 170, 40), (90, 170, 70), (50, 160, 190), (70, 100, 210), (160, 90, 190)]


if len(sys.argv) != 4:
    raise SystemExit(__doc__)
source, model, output = map(Path, sys.argv[1:])
if output.exists():
    raise SystemExit(f"Output exists: {output}")
seconds, angles = read(source)
tips = np.array([flange(a)[0] for a in angles])

moves = split(angles)
if len(moves) != 4:
    raise SystemExit(f"Expected 4 moves, found {len(moves)}")
last = min(len(seconds), moves[-1][1] + 30)

with rr.RecordingStream("wmx3-r2-arm") as stream:
    stream.save(output)
    stream.log("arm", rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)
    log_arm(stream, model, seconds[:last], angles[:last])
    stream.log("arm/points", rr.Points3D([A, B], radii=0.012, colors=GRAY, labels=["A", "B"], show_labels=True), static=True)

    # The path of the flange grows while it moves.
    for name, (begin, end), color in (("joints", moves[1], ORANGE), ("line", moves[2], BLUE)):
        for i in range(begin + 4, end + 4, 4):
            i = min(i, end)
            stream.set_time("time", duration=seconds[i])
            stream.log(f"arm/path_{name}", rr.LineStrips3D([tips[begin:i + 1]], colors=color, radii=0.004))

    direction = (B - A) / np.linalg.norm(B - A)
    offset = np.linalg.norm((tips - A) - np.outer((tips - A) @ direction, direction), axis=1) * 1000
    for i in range(6):
        stream.log(f"angle/joint{i + 1}", rr.SeriesLines(colors=COLORS[i], widths=2), static=True)
    for name, color in (("joints", ORANGE), ("line", BLUE)):
        stream.log(f"distance/{name}", rr.SeriesLines(colors=color, widths=2.5), static=True)
    for i in range(last):
        stream.set_time("time", duration=seconds[i])
        # A moving 100 ms window over the recorded samples, including pauses.
        first = np.searchsorted(seconds, seconds[i] - 0.1)
        stream.log("arm/recent", rr.Points3D(tips[first:i + 1], radii=0.006, colors=(40, 200, 125)))
        for j in range(6):
            stream.log(f"angle/joint{j + 1}", rr.Scalars(np.degrees(angles[i, j])))
        for name, (begin, end) in (("joints", moves[1]), ("line", moves[2])):
            if begin <= i <= end:
                stream.log(f"distance/{name}", rr.Scalars(offset[i]))
    for name, (begin, end) in (("joints", moves[1]), ("line", moves[2])):
        print(name, "seconds", round(seconds[end] - seconds[begin], 2), "largest distance from the line [mm]", round(offset[begin:end + 1].max(), 2))

    notes = [f"# {source.name}", f"{last} samples over {seconds[last-1] - seconds[0]:.3f} s.",
             "Green dots show flange samples from the last 100 ms."]
    for name, (begin, end) in (("Joint motion", moves[1]), ("Linear motion", moves[2])):
        notes.append(f"{name} took {seconds[end] - seconds[begin]:.3f} s. "
                     f"Maximum distance from line AB was {offset[begin:end + 1].max():.3f} mm.")
    stream.log("info", rr.TextDocument("\n\n".join(notes), media_type="text/markdown"), static=True)
    motion = rrb.Horizontal(
        rrb.Spatial3DView(
            origin="arm", name="CR3A | Green: last 100 ms", line_grid=rrb.LineGrid3D(spacing=0.1),
            eye_controls=rrb.EyeControls3D(position=(1.05, 0.2, 0.9), look_target=(0.1, -0.02, 0.32), eye_up=(0, 0, 1))),
        rrb.Vertical(
            rrb.TimeSeriesView(origin="distance", name="Distance from the straight line [mm]", plot_legend=rrb.Corner2D.RightTop),
            rrb.TimeSeriesView(origin="angle", name="Joint angles [deg]")),
        column_shares=[3, 2], name="Motion")
    stream.send_blueprint(rrb.Blueprint(
        rrb.Tabs(motion, rrb.TextDocumentView(origin="/info", name="Measurements"), active_tab=0),
        rrb.TimePanel(state="collapsed", loop_mode="all"),
        rrb.BlueprintPanel(state="collapsed"), rrb.SelectionPanel(state="collapsed")))
