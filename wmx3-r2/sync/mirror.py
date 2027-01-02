"""Two arms that face each other and draw the same star on both sides of a board, like a hand and its image in a mirror."""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "arm"))
from kinematics import flange, solve

BOARD, THICKNESS, HEIGHT = 0.50, 0.01, 0.45  # From each base to its side of the board, and the middle of the star [m].
DISTANCE = 2 * BOARD + THICKNESS  # Between the two bases.
TOOL = 0.05
DURATION = 8.0
SEED = np.radians([22, -19, -68, 87, 68, 0])
FORWARD = np.array([[0.0, 0, 1], [-1, 0, 0], [0, -1, 0]])  # The tool points at the board.


def star(t):
    """y and z on the board, in the frame of the left arm."""
    x = np.clip(t / DURATION, 0, 1)
    angle = 2 * np.pi * x**3 * (10 - 15 * x + 6 * x * x)
    radius = 0.085 + 0.03 * np.cos(5 * angle)
    return np.stack([radius * np.sin(angle), HEIGHT + radius * np.cos(angle)], -1)


def plan(side, step=0.02):
    """Seconds and joint angles. The right arm is turned by 180 degrees, so y has the other sign in its own frame."""
    sign = 1 if side == "left" else -1
    seconds = np.linspace(0, DURATION, int(round(DURATION / step)) + 1)
    angles, rows = SEED, []
    for y, z in star(seconds):
        angles = solve([BOARD - TOOL, sign * y, z], FORWARD, angles)
        rows.append(angles)
    return seconds, np.array(rows)


def tips(side, rows):
    """Tips of the tool in the frame of the left arm."""
    poses = [flange(q)[:2] for q in rows]
    points = np.array([p + TOOL * r[:, 2] for p, r in poses])
    return points if side == "left" else points * [-1, -1, 1] + [DISTANCE, 0, 0]


def reflect(points):
    """The same points seen in a mirror in the middle of the board."""
    return points * [-1, 1, 1] + [DISTANCE, 0, 0]
