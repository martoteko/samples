"""Turn a CSV file of record_joints.py into a Rerun recording with a 3D model of the arm.

Usage: python arm_to_rrd.py <CSV file> <movensys-manipulator directory> <new RRD file>
The 3D model is in https://github.com/movensys/movensys-manipulator (MIT License).
"""
import csv
import sys
from pathlib import Path

import numpy as np
import rerun as rr
import rerun.blueprint as rrb

from kinematics import JOINTS, flange, rotation

A, B = np.array([0.33, 0.25, 0.25]), np.array([0.33, -0.30, 0.25])
ORANGE, BLUE, GRAY = (240, 120, 20), (30, 120, 240), (150, 150, 150)
COLORS = [(230, 90, 60), (240, 170, 40), (90, 170, 70), (50, 160, 190), (70, 100, 210), (160, 90, 190)]


def mesh(path):
    """A binary STL file with shared corners, which is much smaller than separate triangles."""
    data = np.frombuffer(path.read_bytes()[84:], dtype=[("normal", "<3f4"), ("corners", "<9f4"), ("attribute", "<u2")])
    corners = data["corners"].reshape(-1, 3)
    normals = np.repeat(data["normal"], 3, axis=0)
    # Corners are shared only between triangles that face almost the same way, so that edges stay sharp.
    key = np.hstack([np.round(corners * 1e5), np.round(normals * 2)]).astype(np.int32)
    _, first, index = np.unique(key, axis=0, return_index=True, return_inverse=True)
    total = np.zeros((len(first), 3))
    np.add.at(total, index.ravel(), normals)
    total /= np.maximum(np.linalg.norm(total, axis=1, keepdims=True), 1e-9)
    return corners[first], index.reshape(-1, 3), total


if len(sys.argv) != 4:
    raise SystemExit(__doc__)
source, model, output = map(Path, sys.argv[1:])
if output.exists():
    raise SystemExit(f"Output exists: {output}")
with source.open(newline="") as f:
    rows = np.array([[float(x) for x in row] for row in list(csv.reader(f))[1:]])
seconds, angles = rows[:, 0], rows[:, 1:]
tips = np.array([flange(a)[0] for a in angles])

# The moves are separated by at least 0.2 s without motion.
still = np.r_[np.abs(np.diff(angles, axis=0)).max(axis=1) < 1e-6, True]
moves, begin = [], None
for i in range(len(rows)):
    if not still[i] and begin is None:
        begin = i
    if begin is not None and still[i:i + 20].all():
        moves.append((begin, i))
        begin = None
if len(moves) != 4:
    raise SystemExit(f"Expected 4 moves, found {len(moves)}")
last = min(len(rows), moves[-1][1] + 30)

with rr.RecordingStream("wmx3-r2-arm") as stream:
    stream.save(output)
    stream.log("arm", rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)
    assets = model / "movensys_manipulator_description/urdf/dobot_cr3a/assets"
    path = "arm/link0"
    for i in range(7):
        corners, triangles, normals = mesh(assets / f"Link{i}.STL")
        color = (90, 95, 105) if i == 0 else (225, 228, 232)
        stream.log(f"{path}/mesh", rr.Mesh3D(vertex_positions=corners, triangle_indices=triangles, vertex_normals=normals, albedo_factor=color), static=True)
        if i == 0:  # The model turns only this mesh.
            stream.log(f"{path}/mesh", rr.Transform3D(mat3x3=rotation(0, 0, -1.57)), static=True)
        if i < 6:
            path += f"/link{i + 1}"
            xyz, rpy = JOINTS[i]
            for t, a in zip(seconds[:last], angles[:last, i]):
                stream.set_time("time", duration=t)
                stream.log(path, rr.Transform3D(translation=xyz, mat3x3=rotation(*rpy) @ rotation(0, 0, a)))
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
        for j in range(6):
            stream.log(f"angle/joint{j + 1}", rr.Scalars(np.degrees(angles[i, j])))
        for name, (begin, end) in (("joints", moves[1]), ("line", moves[2])):
            if begin <= i <= end:
                stream.log(f"distance/{name}", rr.Scalars(offset[i]))
    for name, (begin, end) in (("joints", moves[1]), ("line", moves[2])):
        print(name, "seconds", round(seconds[end] - seconds[begin], 2), "largest distance from the line [mm]", round(offset[begin:end + 1].max(), 2))

    stream.send_blueprint(rrb.Blueprint(
        rrb.Horizontal(
            rrb.Spatial3DView(
                origin="arm", name="CR3A", line_grid=rrb.LineGrid3D(spacing=0.1),
                eye_controls=rrb.EyeControls3D(position=(1.05, 0.2, 0.9), look_target=(0.1, -0.02, 0.32), eye_up=(0, 0, 1))),
            rrb.Vertical(
                rrb.TimeSeriesView(origin="distance", name="Distance from the straight line [mm]", plot_legend=rrb.Corner2D.RightTop),
                rrb.TimeSeriesView(origin="angle", name="Joint angles [deg]")),
            column_shares=[3, 2]),
        rrb.TimePanel(state="collapsed", loop_mode="all"),
        rrb.BlueprintPanel(state="collapsed"), rrb.SelectionPanel(state="collapsed")))
