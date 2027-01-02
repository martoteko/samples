"""Did the arm and the XY stage start together and stay together? For robot.cpp, modes stage-...

Usage: python3 stage.py <CSV file>...
"""
import csv
import sys
from collections import Counter
from pathlib import Path

import numpy as np

from measure import flange


def read(path):
    """Positions of the six joints [deg] and of the stage [mm], every 1 ms."""
    with Path(path).open(newline="") as f:
        rows = np.array([[float(x) for x in row[:9]] for row in list(csv.reader(f))[1:]])
    return rows[:, 1:7], rows[:, 7:9]


def starts(positions):
    """Cycles in which a move starts after at least 10 cycles without motion."""
    moving = np.abs(np.diff(positions, axis=0)).max(axis=1) > 1e-9
    return np.array([i for i in np.flatnonzero(moving) if not moving[max(i - 10, 0):i].any()])


def distances(angles, stage):
    """How far the hand moved away from its place above the stage [mm], and the positions of the hand."""
    hand = np.array([flange(a)[0][:2] for a in np.radians(angles)]) * 1000
    return np.linalg.norm((hand - hand[0]) - (stage - stage[0]), axis=1), hand


def main(paths):
    for path in paths:
        angles, stage = read(path)
        arm_starts, stage_starts = starts(angles), starts(stage)
        if len(arm_starts) != len(stage_starts):
            raise SystemExit(f"{path}: {len(arm_starts)} starts of the arm, {len(stage_starts)} of the stage")
        late = Counter((stage_starts - arm_starts).tolist())
        text = ", ".join(f"{n} x {cycles} ms" for cycles, n in sorted(late.items()))
        if len(arm_starts) == 1:
            away = distances(angles, stage)[0]
            text += f", apart by up to {away.max():.4f} mm, at the end {away[-1]:.4f} mm"
        print(f"{Path(path).stem}: the stage starts after the arm: {text}")


if __name__ == "__main__":
    main(sys.argv[1:])
