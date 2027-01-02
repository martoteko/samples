"""Write the flange positions of the guide modes into one small CSV file, every 20 ms.

Usage: python3 to_paths.py <directory with joints.csv, line.csv, arc.csv, cspline.csv and bspline.csv> <new CSV file>
"""
import csv
import sys
from pathlib import Path

import numpy as np

from measure import read

if len(sys.argv) != 3:
    raise SystemExit(__doc__)
with open(sys.argv[2], "x", newline="") as f:
    writer = csv.writer(f, lineterminator="\n")
    writer.writerow(["path", "time_ms", "x_mm", "y_mm", "z_mm", "speed_mm_s"])
    for name in ("joints", "line", "arc", "cspline", "bspline"):
        seconds, _, tips, _ = read(Path(sys.argv[1]) / f"{name}.csv")
        speed = np.r_[0, np.linalg.norm(np.diff(tips, axis=0), axis=1)] * 1000
        first, last = np.argmin(np.abs(seconds)), np.flatnonzero(speed > 1e-6)[-1] + 1
        for i in np.r_[np.arange(first, last, 20), last]:
            writer.writerow([name, int(round(seconds[i] * 1000)), *tips[i].round(3), speed[i].round(2)])
