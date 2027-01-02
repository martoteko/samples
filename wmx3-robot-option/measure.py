"""Straightness, speed and smoothness of the moves recorded by robot.cpp.

Usage: python3 measure.py <CSV file>...
The position of the flange is calculated here from the joint angles, not taken from WMX3.
"""
import csv
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "wmx3-r2" / "arm"))
from kinematics import flange  # noqa: E402

A, B = np.array([330.0, 250, 250]), np.array([330.0, -300, 250])  # [mm]


def read(path):
    """Seconds, joint angles [deg], flange positions [mm] and orientations. The time starts at the first cycle that moves."""
    with Path(path).open(newline="") as f:
        rows = np.array([[float(x) for x in row] for row in list(csv.reader(f))[1:]])
    angles = rows[:, 1:7]
    moving = np.flatnonzero(np.abs(np.diff(angles, axis=0)).max(axis=1) > 1e-9)
    angles = angles[max(moving[0] - 200, 0):moving[-1] + 200]
    seconds = (np.arange(len(angles)) - min(moving[0], 200)) / 1000
    poses = [flange(a)[:2] for a in np.radians(angles)]
    return seconds, angles, np.array([p for p, _ in poses]) * 1000, np.array([o for _, o in poses])


def measure(path):
    seconds, angles, tips, turns = read(path)
    direction = (B - A) / np.linalg.norm(B - A)
    away = np.linalg.norm((tips - A) - np.outer((tips - A) @ direction, direction), axis=1)
    speed = np.linalg.norm(np.diff(tips, axis=0), axis=1) * 1000
    velocity = np.diff(angles, axis=0) * 1000
    acceleration = np.diff(velocity, axis=0) * 1000
    tilt = np.degrees(np.arccos(np.clip((np.einsum("nij,ij->n", turns, turns[0]) - 1) / 2, -1, 1)))
    return {
        "time [s]": seconds[np.flatnonzero(speed > 1e-6)[-1] + 1],
        "away from the line [mm]": away.max(),
        "end to B [mm]": np.linalg.norm(tips[-1] - B),
        "turn of the flange [deg]": tilt.max(),
        "flange speed [mm/s]": speed.max(),
        "joint speed [deg/s]": np.abs(velocity).max(),
        "joint acceleration [deg/s^2]": np.abs(acceleration).max(),
        "jump of the acceleration in 1 ms [deg/s^2]": np.abs(np.diff(acceleration, axis=0)).max(),
    }


if __name__ == "__main__":
    for name in sys.argv[1:]:
        print(Path(name).stem)
        for key, value in measure(name).items():
            print(f"  {key}: {value:.5f}")
