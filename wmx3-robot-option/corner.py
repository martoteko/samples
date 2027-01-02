"""Time, distance from the L and speed at the corner of the moves recorded by robot.cpp (modes corner-...).

Usage: python3 corner.py <CSV file>...
"""
import sys
from pathlib import Path

import numpy as np

from measure import read

START, CORNER, END = np.array([250.0, 150, 250]), np.array([400.0, 150, 250]), np.array([400.0, -150, 250])  # [mm]


def to_segment(points, p, q):
    """Distance of every point from the segment between p and q."""
    along = np.clip((points - p) @ (q - p) / ((q - p) @ (q - p)), 0, 1)
    return np.linalg.norm(points - p - along[:, None] * (q - p), axis=1)


def measure(path):
    seconds, angles, tips, _ = read(path)
    speed = np.r_[0, np.linalg.norm(np.diff(tips, axis=0), axis=1)] * 1000
    away = np.minimum(to_segment(tips, START, CORNER), to_segment(tips, CORNER, END))
    gap = np.linalg.norm(tips - CORNER, axis=1)
    velocity = np.diff(tips, axis=0) * 1000
    change = np.linalg.norm(velocity[10:] - velocity[:-10], axis=1) * 100  # Over 10 ms.
    acceleration = np.diff(angles, 2, axis=0) * 1e6
    begin = np.flatnonzero(speed > 1e-6)
    turning = speed[gap < 60]  # Around the corner, without the start and the end of the move.
    return {
        "time [s]": seconds[begin[-1]],
        "away from the L [mm]": away.max(),
        "closest to the corner [mm]": gap.min(),
        "outside x 400 or y 150 [mm]": max(tips[:, 0].max() - 400, tips[:, 1].max() - 150),
        "slowest within 60 mm of the corner [mm/s]": turning.min(),
        "fastest [mm/s]": speed.max(),
        "hand acceleration within 60 mm of the corner [mm/s^2]": change[gap[5:5 + len(change)] < 60].max(),
        "joint acceleration [deg/s^2]": np.abs(acceleration).max(),
        "jump of the acceleration in 1 ms [deg/s^2]": np.abs(np.diff(acceleration, axis=0)).max(),
    }


if __name__ == "__main__":
    for name in sys.argv[1:]:
        print(Path(name).stem)
        for key, value in measure(name).items():
            print(f"  {key}: {value:.4f}")
