"""Trace the spiral of trace_sphere.py while other programs keep the computer busy.

Usage: python3 busy_sphere.py [trajectory | stream] [busy programs] [targets per second] [periods ahead]
The defaults are trajectory, 0, 100 and 5.

"trajectory" sends the whole path once, to joint_trajectory_controller of WMX R2.
"stream" sends one target after another by the clock, to joint_position_controller of WMX R2, as MoveIt Servo does.

Start "./launch.sh arm" first. Simulation only: there is no force sensor, and nothing here checks for collisions.
"""
import subprocess
import sys
import time

import numpy as np
from rclpy.duration import Duration
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from move_arm import NAMES, by_joints, client, node, send
from trace_sphere import LIFT, along_tool, path

TOPIC = '/movensys_manipulator_arm_controller/joint_trajectory'
SPEED = 0.04  # [m/s]


def stream(times, angles, rate, ahead):
    """In each period, send where the arm should be some periods later. When late, skip to the present target."""
    period = 1 / rate
    start, sent = time.monotonic(), []
    while not sent or sent[-1] < times[-1] + 0.2:
        now = time.monotonic() - start
        target = [float(np.interp(now + ahead * period, times, joint)) for joint in angles.T]
        publisher.publish(JointTrajectory(joint_names=NAMES, points=[
            JointTrajectoryPoint(positions=target, time_from_start=Duration(seconds=ahead * period).to_msg())]))
        sent.append(now)
        spent = time.monotonic() - start
        time.sleep((int(spent * rate) + 1) * period - spent)
    gaps = np.diff(sent) * 1000
    print(f'{len(sent)} targets, interval: median {np.median(gaps):.1f} ms, longest {gaps.max():.1f} ms')


if __name__ == '__main__':
    mode, busy, rate, ahead = sys.argv[1:] + ['trajectory', '0', '100', '5'][len(sys.argv) - 1:]
    if mode not in ('trajectory', 'stream'):
        raise SystemExit(__doc__)
    points = path('normal', 10 if mode == 'trajectory' else 100, SPEED)
    approach, leave = along_tool(points[0][1], LIFT), along_tool(points[-1][1], LIFT)
    client.wait_for_server()
    publisher = node.create_publisher(JointTrajectory, TOPIC, 1)
    by_joints(approach[0][1], count=31)
    programs = [subprocess.Popen([sys.executable, '-c', 'while True: pass']) for _ in range(int(busy))]
    try:
        send(approach)
        begin = time.monotonic()
        if mode == 'trajectory':
            send(points)
        else:
            stream(np.array([t for t, _ in points]), np.array([a for _, a in points]), float(rate), float(ahead))
        print(f'{busy} busy programs, {time.monotonic() - begin:.2f} s')
    finally:
        for program in programs:
            program.kill()
    time.sleep(1)
    send([(1.0 - t, angles) for t, angles in reversed(leave)])
    by_joints(np.zeros(6), count=31)
