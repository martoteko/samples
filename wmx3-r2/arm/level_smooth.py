"""Carry a plate around a box as in level_plate.py, but on a path without corners.

Usage: python3 level_smooth.py [largest tilt in degrees] [attempts] [tests]
       python3 level_smooth.py <CSV file of level_to_rrd.py>
The defaults are 5, 4 and 0. MoveIt 2 finds a path, and this program rounds it off: it turns the path into the position and the heading
of the hand, averages along the path, and lets the hand point straight down everywhere. So the plate stays level however round the path is.
It chooses new times, lets MoveIt 2 check the trajectory that WMX3 will make of it, every 10 ms, and sends it to WMX R2.
With a number of tests, the arm only goes to the start, and the program compares the plans of MoveIt 2 with the rounded paths.
With a CSV file, it rounds off the path in that file instead of a new plan.
Start "./launch.sh arm" and "ros2 launch arm/moveit/moveit.launch.py" first. Simulation only: nothing holds the plate.
"""
import csv
import sys
import time

import numpy as np
from moveit_msgs.msg import RobotState
from moveit_msgs.srv import GetStateValidity

from avoid_box import call, remove_box, validity_client
from kinematics import flange, solve
from level_plate import carry, hold_plate, show, tilt_of, to_start
from move_arm import NAMES, send

LIMIT = 1.0  # Of every joint, as in the plans of MoveIt 2 [rad/s and rad/s^2].
COUNT = 400  # Points on the path.
ARM = 0.2  # A turn of 1 rad counts as much as this distance [m].
WINDOW = 0.3  # Averaged over time at the end, so that the acceleration does not jump [s].
CHECK = 0.01  # Between two collision checks [s]. At 1 rad/s, a joint turns 0.01 rad in this time.


def to_hand(joints):
    """The position and the heading of the hand for each row of joint angles, at equal distances along the path."""
    poses = [flange(angles)[:2] for angles in joints]
    heading = np.unwrap([np.arctan2(r[1, 0], r[0, 0]) for _, r in poses])
    path = np.column_stack([[p for p, _ in poses], ARM * heading])
    far = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))])
    return np.array([np.interp(np.linspace(0, far[-1], COUNT), far, column) for column in path.T]).T


def round_off(path, width):
    """Each point becomes the average of the path around it. The width is a part of the path (up to 0.6) in the middle, and 0 at both ends."""
    steps = np.arange(len(path), dtype=float)
    half = width / 2 * steps[-1] * np.sin(np.pi * steps / steps[-1])  # Without a jump in its slope, which would be a new corner.
    half[0] = half[-1] = 0
    total = np.vstack([np.zeros(path.shape[1]), np.cumsum((path[1:] + path[:-1]) / 2, axis=0)])
    sums = np.array([np.interp(steps + half, steps, column) - np.interp(steps - half, steps, column) for column in total.T]).T
    return np.where(half[:, None] > 0.5, sums / np.maximum(2 * half, 1)[:, None], path)


def to_joints(path, start):
    """Joint angles with the hand straight down at each point."""
    joints = [np.array(start)]
    for x, y, z, turn in path[1:]:
        c, s = np.cos(turn / ARM), np.sin(turn / ARM)
        joints.append(solve([x, y, z], np.array([[c, s, 0], [s, -c, 0], [0, 0, -1]]), joints[-1]))
    return np.array(joints)


def free(joints):
    """Ask MoveIt 2 whether the arm and the plate touch nothing."""
    for angles in joints:
        state = RobotState(is_diff=True)  # A difference, so that the plate stays in the hand.
        state.joint_state.name, state.joint_state.position = NAMES, [float(a) for a in angles]
        if not call(validity_client, GetStateValidity.Request(robot_state=state, group_name='arm')).valid:
            return False
    return True


def between(points, step=CHECK):
    """Joint angles at every step, as StartCSplinePos fills in the points: a cubic spline that starts and ends at rest."""
    t, q = np.array([p[0] for p in points]), np.array([p[1] for p in points])
    h, slope = np.diff(t), np.diff(q, axis=0) / np.diff(t)[:, None]
    a = np.diag(np.append(h, 0) + np.append(0, h)) * 2 + np.diag(h, 1) + np.diag(h, -1)
    bend = np.linalg.solve(a, 6 * np.diff(slope, axis=0, prepend=0 * slope[:1], append=0 * slope[:1]))
    x = np.append(np.arange(0, t[-1], step), t[-1])
    i = np.clip(np.searchsorted(t, x, side='right') - 1, 0, len(h) - 1)
    u, v, w = (x - t[i])[:, None], (t[i + 1] - x)[:, None], h[i][:, None]
    return (bend[i] * v**3 + bend[i + 1] * u**3) / (6 * w) + (q[i] / w - bend[i] * w / 6) * v + (q[i + 1] / w - bend[i + 1] * w / 6) * u


def times(joints, limit=LIMIT):
    """When to be at each point, as early as the limits of the joints allow.

    With the speed u = (steps per second)^2, a joint accelerates at slope * u' / 2 + bend * u.
    """
    slope = np.gradient(joints, axis=0)
    bend = np.gradient(slope, axis=0)
    slope = np.where(np.abs(slope) < 1e-7, 1e-7, slope)
    most = np.minimum((limit / np.abs(slope)).min(axis=1)**2, (limit / np.maximum(np.abs(bend), 1e-9)).min(axis=1))

    def change(i, u):  # The lowest and the highest u' / 2 at this point.
        ends = (-limit - bend[i] * u) / slope[i], (limit - bend[i] * u) / slope[i]
        return np.minimum(*ends).max(), np.maximum(*ends).min()

    for i in range(len(most)):
        while np.subtract(*change(i, most[i])) > 0:
            most[i] *= 0.97
    most[0] = most[-1] = 0
    for i in range(len(most) - 1, 0, -1):  # Slow enough to brake for what comes.
        most[i - 1] = min(most[i - 1], most[i] - 2 * min(change(i, most[i])[0], 0))
    for i in range(len(most) - 1):  # And no faster than the joints can speed up.
        most[i + 1] = min(most[i + 1], most[i] + 2 * max(change(i, most[i])[1], 0))
    speed = np.sqrt(most)
    return np.concatenate([[0], np.cumsum(2 / (speed[1:] + speed[:-1]))])


def smooth_out(joints):
    """Points (seconds, six joint angles) on a round path near this one, or None if there is none."""
    path = to_hand(joints)
    for width in (0.6, 0.4, 0.25, 0.15):  # The rounder, the better, but the plate must not touch the box.
        try:
            round_path = to_joints(round_off(round_off(path, width), width), joints[0])
        except ValueError:  # No joint angles for this pose.
            continue
        if np.abs(round_path[-1] - joints[-1]).max() > 0.001:
            continue
        when = times(round_path)
        end = when[-1] + WINDOW
        points = [(t, [np.interp(np.linspace(t - WINDOW, t, 61), when, column).mean() for column in round_path.T])
                  for t in np.linspace(0, end, int(np.ceil(end / 0.1)) + 1)]
        if free(between(points)):
            return points
    return None


if __name__ == '__main__':
    given = len(sys.argv) == 2 and sys.argv[1].endswith('.csv')
    tilt, attempts, count = (5, 4, 0) if given else (
        kind(text) for kind, text in zip((float, int, int), sys.argv[1:] + ['5', '4', '0'][len(sys.argv) - 1:]))
    goal = to_start()
    before, after, waits, tilts = [], [], [], []
    for _ in range(count or 20):
        if given:
            with open(sys.argv[1], newline='') as f:
                rows = list(csv.DictReader(f))
            joints, seconds = np.array([[float(row[f'joint{i}_rad']) for i in range(1, 7)] for row in rows]), float(rows[-1]['time_s'])
        else:
            plan = carry(goal, tilt, attempts, move=False)
            if not plan:
                continue
            joints, last = np.array([p.positions for p in plan.points]), plan.points[-1].time_from_start
            seconds = last.sec + last.nanosec / 1e9
        begin = time.time()
        points = smooth_out(joints)
        if points:
            before.append(seconds)
            after.append(points[-1][0])
            waits.append(time.time() - begin)
            tilts.append(max(tilt_of(angles) for angles in between(points)))
            print(f'{seconds:.2f} s before, {after[-1]:.2f} s after, tilt up to {tilts[-1]:.2f} deg', flush=True)
            if not count:
                send(points)
                break
        elif given:
            raise SystemExit('No round path')
    if count and after:
        print(f'{len(after)} of {count} paths')
        for name, values in zip(('before [s]', 'after [s]', 'rounding off [s]', 'largest tilt [deg]'), (before, after, waits, tilts)):
            show(name, values, 2)
    remove_box('box')
    hold_plate(False)
