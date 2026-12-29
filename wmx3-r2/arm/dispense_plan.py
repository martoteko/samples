"""Where the output of dispense_sphere.py switches: every 60 degrees around the sphere."""
import numpy as np

from sphere import spiral

SPEED = 0.04  # [m/s]
SECTOR = np.radians(60)


def sector(points):
    """The number of the 60-degree sector around the sphere for points or normals. The output is on in the even ones."""
    return np.floor(np.arctan2(points[..., 1], points[..., 0]) / SECTOR).astype(int) % 6


def crossings(points):
    """(index with a fraction, on) for every change of sector along the points."""
    turn = np.unwrap(np.arctan2(points[:, 1], points[:, 0])) / SECTOR
    before = np.flatnonzero(np.diff(np.floor(turn)))
    return [(i + (np.floor(turn[i + 1]) - turn[i]) / (turn[i + 1] - turn[i]), int(np.floor(turn[i + 1])) % 2 == 0) for i in before]


def switches():
    """(seconds, on) for every switch along the spiral. The output is off at both ends."""
    step = 0.001
    times = np.arange(0, spiral(SPEED)[1], step)
    return [(index * step, on) for index, on in crossings(spiral(SPEED, times)[0])]
