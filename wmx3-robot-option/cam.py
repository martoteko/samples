"""How well do the arm and the XY stage stay together on an electronic cam? For robot.cpp, modes cam-...

Usage: python3 cam.py <CSV file>...
"""
import sys
from pathlib import Path

import numpy as np

from stage import distances, read, starts


def main(paths):
    for path in paths:
        angles, stage = read(path)
        away, hand = distances(angles, stage)
        late = (starts(stage) - starts(angles)).tolist()
        speed = np.linalg.norm(np.diff(hand, axis=0), axis=1) * 1000
        steps = np.abs(np.diff(angles, n=2, axis=0)).max() * 1e6  # [deg/s^2]
        print(f"{Path(path).stem}: the stage starts {late} ms after the arm, apart by up to {away.max():.4f} mm, at the end {away[-1]:.4f} mm, "
              f"hand up to {speed.max():.1f} mm/s, largest joint acceleration {steps:.0f} deg/s^2")


if __name__ == "__main__":
    main(sys.argv[1:])
