"""A star, a diamond, and a circle that the table and the tip of the arm follow side by side.

Both move along the same path, so the tip has to stay on the mark in the middle of the sheet.

Usage: python3 shapes.py <new CSV file>     writes the trajectory for spline_start
"""
import sys

import numpy as np

from flower import CENTER, NAMES, SEED, TOOL, flange, solve

MIDDLE = np.array([0.43, 0.0])  # Of the shapes and of the sheet, in the frame of the arm [m].
RADIUS = 0.10
STAR, DIAMOND, CIRCLE = 1.2, 1.0, 3.5  # Seconds for one edge of the star, one edge of the diamond, and the circle.
DURATION = 5 * STAR + 4 * DIAMOND + CIRCLE


def corner(turn):
    """A point on the circle around the mark. 0 is the far end, where every shape starts and ends."""
    return RADIUS * np.stack([np.cos(2 * np.pi * turn), np.sin(2 * np.pi * turn)], -1)


def smooth(x):
    return x**3 * (10 - 15 * x + 6 * x * x)


def path(seconds):
    """x and y from the middle [m]. The motion stops at each corner, so that the corners stay sharp."""
    edges = [(STAR, 2 * i / 5, 2 * (i + 1) / 5) for i in range(5)] + [(DIAMOND, i / 4, (i + 1) / 4) for i in range(4)]
    result, begin = np.zeros((len(seconds), 2)), 0.0
    for length, a, b in edges:
        part = (seconds >= begin - 1e-9)
        share = smooth(np.clip((seconds[part] - begin) / length, 0, 1))[:, None]
        result[part] = corner(a) * (1 - share) + corner(b) * share
        begin += length
    part = seconds >= begin - 1e-9
    result[part] = corner(smooth(np.clip((seconds[part] - begin) / CIRCLE, 0, 1)))
    return result


def plan(step=0.05):
    """Seconds, and the angles of the arm [rad] with the position of the table [m]."""
    seconds = np.linspace(0, DURATION, int(round(DURATION / step)) + 1)
    points, down = path(seconds), flange(SEED)[1]
    angles = solve([0.35, 0, 0.1], down, SEED)
    for height in np.linspace(0.1, CENTER[2] + TOOL, 8):
        angles = solve([MIDDLE[0] + RADIUS, 0, height], down, angles)
    rows = []
    for x, y in points:
        angles = solve([MIDDLE[0] + x, MIDDLE[1] + y, CENTER[2] + TOOL], down, angles)
        rows.append(angles)
    return seconds, np.hstack([rows, points])


def from_mark(rows):
    """x and y of the tip, seen from the mark on the sheet [m]."""
    return np.array([flange(q[:6])[0][:2] for q in rows]) - MIDDLE - rows[:, 6:8]


if __name__ == "__main__":
    seconds, rows = plan()
    np.savetxt(sys.argv[1], np.column_stack([seconds * 1000, rows, np.zeros_like(rows)]), delimiter=",", fmt="%.10f")
