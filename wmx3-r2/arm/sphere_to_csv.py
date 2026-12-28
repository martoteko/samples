"""Write the gap, speed and tilt of the tool on the spiral, every 5 ms, from a CSV file of record_cycles and trace_sphere.py.

Usage: python3 sphere_to_csv.py <CSV file> <new CSV file>
"""
import csv
import sys

import numpy as np

from sphere_to_rrd import CYCLE, MARGIN, show, trace

if len(sys.argv) != 3:
    raise SystemExit(__doc__)
run = trace(sys.argv[1])
show(sys.argv[1], run)
with open(sys.argv[2], 'x', newline='') as f:
    writer = csv.writer(f)
    writer.writerow(['seconds', 'gap_mm', 'speed_mm_s', 'tilt_deg', 'fastest_joint_rad_s', 'largest_joint_acceleration_rad_s2'])
    for i in range(0, len(run['gap']), 5):
        writer.writerow([f'{(i - MARGIN) * CYCLE:.3f}', *(f'{run[name][i]:.4f}' for name in ('gap', 'speed', 'tilt')),
                         *(f'{np.abs(run[name][i]).max():.4f}' for name in ('joint speed', 'joint acceleration'))])
