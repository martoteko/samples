"""A flower of 0.5 m that the arm draws on a sheet on an XY table: the arm draws small circles while the table moves on a large one.

Usage: python3 flower.py <new CSV file> [ms between the points]     writes the trajectory for spline_start
       python3 flower.py                                            checks what the arm could reach alone
"""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "arm"))
from kinematics import flange, solve

CENTER = np.array([0.38, 0.0, -0.10])  # Of the small circles, in the frame of the arm. The sheet is at this height [m].
TABLE_RADIUS, ARM_RADIUS, TURNS = 0.20, 0.05, 8
DURATION, RAMP = 14.0, 1.5
TOOL = 0.05
SEED = np.radians([0, 0, -90, 0, 90, 0])
NAMES = [f"joint{i}" for i in range(1, 7)] + ["table_x", "table_y"]


def phase(t):
    """From 0 to 2 pi at constant speed, with smooth ends."""
    def area(x):  # Integral of a smooth step from 0 to 1.
        x = np.clip(x, 0, 1)
        return x**4 * (2.5 - 3 * x + x * x)
    t = np.clip(t, 0, DURATION)
    steady = np.clip(t - RAMP, 0, DURATION - 2 * RAMP)
    braking = np.where(t > DURATION - RAMP, RAMP * (0.5 - area((DURATION - t) / RAMP)), 0)
    return 2 * np.pi / (DURATION - RAMP) * (RAMP * area(t / RAMP) + steady + braking)


def table(p):
    return -TABLE_RADIUS * np.stack([np.cos(p), np.sin(p)], -1)


def pen(p):
    return CENTER[:2] + ARM_RADIUS * np.stack([np.cos(TURNS * p), np.sin(TURNS * p)], -1)


def figure(p):
    """The line on the sheet."""
    return pen(p) - CENTER[:2] - table(p)


def plan(step=0.05):
    """Seconds, and the angles of the arm [rad] with the position of the table [m]."""
    seconds = np.linspace(0, DURATION, int(round(DURATION / step)) + 1)
    phases, down = phase(seconds), flange(SEED)[1]
    angles = solve([0.35, 0, 0.1], down, SEED)
    for height in np.linspace(0.1, CENTER[2] + TOOL, 8):
        angles = solve([CENTER[0] + ARM_RADIUS, 0, height], down, angles)
    rows = []
    for x, y in pen(phases):
        angles = solve([x, y, CENTER[2] + TOOL], down, angles)
        rows.append(angles)
    return seconds, np.hstack([rows, table(phases)])


def mark(rows):
    """Where the pen is on the sheet, for rows of eight positions."""
    return np.array([flange(q[:6])[0][:2] for q in rows]) - CENTER[:2] - rows[:, 6:8]


if __name__ == "__main__":
    if len(sys.argv) > 1:
        seconds, rows = plan(float(sys.argv[2]) / 1000 if len(sys.argv) > 2 else 0.05)
        # PVT also needs the speed at each point: the slope over 2 ms.
        fine = plan(0.001)[1]
        index = np.round(seconds * 1000).astype(int)
        speeds = (fine[np.minimum(index + 1, len(fine) - 1)] - fine[np.maximum(index - 1, 0)]) / 0.002
        speeds[[0, -1]] = 0
        np.savetxt(sys.argv[1], np.column_stack([seconds * 1000, rows, speeds]), delimiter=",", fmt="%.10f")
    else:
        down, start, missing = flange(SEED)[1], plan()[1][0][:6], 0
        directions = np.linspace(0, 2 * np.pi, 72, endpoint=False)
        for a in directions:
            try:
                solve([*(CENTER[:2] + (TABLE_RADIUS + ARM_RADIUS) * np.array([np.cos(a), np.sin(a)])), CENTER[2] + TOOL], down, start)
            except ValueError:
                missing += 1
        print(f"Outline of the flower: the arm alone cannot reach {missing} of {len(directions)} directions")
