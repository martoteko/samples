"""The 3D model of the CR3A in https://github.com/movensys/movensys-manipulator (MIT License), for Rerun recordings."""
import csv
from pathlib import Path

import numpy as np
import rerun as rr

from kinematics import JOINTS, rotation

ASSETS = "movensys_manipulator_description/urdf/dobot_cr3a/assets"


def read(path):
    """Seconds and joint angles from a CSV file of record_joints.py."""
    with Path(path).open(newline="") as f:
        rows = np.array([[float(x) for x in row] for row in list(csv.reader(f))[1:]])
    return rows[:, 0], rows[:, 1:]


def split(angles):
    """First and last row of each move. The moves are separated by at least 0.2 s without motion."""
    still = np.r_[np.abs(np.diff(angles, axis=0)).max(axis=1) < 1e-6, True]
    moves, begin = [], None
    for i in range(len(angles)):
        if not still[i] and begin is None:
            begin = i
        if begin is not None and still[i:i + 20].all():
            moves.append((begin, i))
            begin = None
    return moves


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


def log_arm(stream, directory, seconds, angles, root="arm"):
    """The arm at every sample."""
    path = f"{root}/link0"
    for i in range(7):
        corners, triangles, normals = mesh(Path(directory) / ASSETS / f"Link{i}.STL")
        color = (90, 95, 105) if i == 0 else (225, 228, 232)
        stream.log(f"{path}/mesh", rr.Mesh3D(vertex_positions=corners, triangle_indices=triangles, vertex_normals=normals, albedo_factor=color), static=True)
        if i == 0:  # The model turns only this mesh.
            stream.log(f"{path}/mesh", rr.Transform3D(mat3x3=rotation(0, 0, -1.57)), static=True)
        if i < 6:
            path += f"/link{i + 1}"
            xyz, rpy = JOINTS[i]
            for t, a in zip(seconds, angles[:, i]):
                stream.set_time("time", duration=t)
                stream.log(path, rr.Transform3D(translation=xyz, mat3x3=rotation(*rpy) @ rotation(0, 0, a)))
