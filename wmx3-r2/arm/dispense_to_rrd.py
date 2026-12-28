"""Show where the output of dispense_sphere.py switched, from CSV files of record_cycles.

Usage: python dispense_to_rrd.py <CSV file> ...
"""
import csv
import sys
from pathlib import Path

import numpy as np

from dispense_plan import crossings, sector
from sphere import CENTER, tool
from sphere_to_rrd import CYCLE

STILL = 300  # Cycles without motion that separate two moves.


def trace(path):
    """The longest move in the file, and for each place where the output should switch: how far away it switched [mm]."""
    with open(path, newline='') as f:
        rows = np.array([[float(x) for x in row] for row in list(csv.reader(f))[1:]])
    moving = np.flatnonzero(np.abs(rows[:, 7:13]).max(axis=1) > 1e-6)
    move = max(np.split(moving, np.flatnonzero(np.diff(moving) > STILL) + 1), key=len)
    part = slice(move[0], move[-1] + 1)
    angles, output = rows[part, 1:7], rows[part, 13].astype(int) & 1
    tips = np.array([tool(a)[0] for a in angles])
    length = np.r_[0, np.cumsum(np.linalg.norm(np.diff(tips, axis=0), axis=1))] * 1000
    places = crossings(tips - CENTER)  # (cycle with a fraction, on)
    switched = np.flatnonzero(np.diff(output)) + 1
    errors = []
    for cycle, on in places:
        # The switch of the same direction that is nearest to the place.
        same = switched[output[switched] == on]
        nearest = same[np.abs(same - cycle).argmin()] if len(same) else np.nan
        errors.append(np.interp(nearest, np.arange(len(length)), length) - np.interp(cycle, np.arange(len(length)), length))
    return {'angles': angles, 'tips': tips, 'output': output, 'errors': np.array(errors), 'switched': switched, 'places': places}


def show(path, run):
    e = run['errors']
    print(f"{Path(path).name}: {len(run['switched'])} of {len(e)} switches, {e.min():.2f} to {e.max():.2f} mm from the place, median {np.median(e):.2f} mm")


if __name__ == '__main__':
    for path in sys.argv[1:]:
        show(path, trace(path))
