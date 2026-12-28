"""Trace a spiral on a sphere at constant speed with a six-axis arm (Dobot CR3A) in Simulation.

Usage: python3 trace_sphere.py [normal | down] [points per second] [speed in mm/s]
The defaults are normal, 10 and 40. "normal" keeps the tool perpendicular to the surface, "down" keeps it vertical.

Start "./launch.sh arm" first. Simulation only: there is no force sensor, and nothing here checks for collisions.
"""
import sys

import numpy as np

from kinematics import flange, solve
from move_arm import READY, by_joints, client, send, smooth
from sphere import CENTER, RADIUS, TOOL, lean, spiral, touch


LIFT = 0.02  # Between the tool and the sphere before and after the spiral [m].


def path(mode, rate, speed):
    """Seconds, joint angles, and the normal at each point of the spiral."""
    down = flange(READY)[1]
    total = spiral(speed)[1]
    times = np.linspace(0, total, round(total * rate) + 1)
    angles = solve(CENTER + (RADIUS + TOOL) * np.array([0, 0, 1]), down, READY)
    points = []
    for t, normal in zip(times, spiral(speed, times)[0]):
        angles = touch(normal, lean(normal, down) if mode == 'normal' else down, angles)
        points.append((t, angles))
    return points


def along_tool(angles, distance, seconds=1.0):
    """Points on a line along the tool, from distance [m] in front of these joint angles up to them."""
    position, orientation, _ = flange(angles)
    points = []
    for t in np.linspace(1, 0, 11):
        angles = solve(position - distance * smooth(t) * orientation[:, 2], orientation, angles)
        points.append(((1 - t) * seconds, angles))
    return points


if __name__ == '__main__':
    mode, rate, speed = sys.argv[1:] + ['normal', '10', '40'][len(sys.argv) - 1:]
    if mode not in ('normal', 'down'):
        raise SystemExit(__doc__)
    points = path(mode, float(rate), float(speed) / 1000)
    print(len(points), 'points,', round(points[-1][0], 2), 's')
    client.wait_for_server()
    approach, leave = along_tool(points[0][1], LIFT), along_tool(points[-1][1], LIFT)
    by_joints(approach[0][1], count=31)
    send(approach)
    send(points)
    send([(1.0 - t, angles) for t, angles in reversed(leave)])
    by_joints(np.zeros(6), count=31)
