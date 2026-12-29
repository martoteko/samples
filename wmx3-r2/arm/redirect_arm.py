"""Send the arm from A to B, and change the destination to C on the way.

Usage: python3 redirect_arm.py [seamless | cancel | overwrite] [busy programs] [seconds until the change]
The defaults are seamless, 0 and 1.2.

"seamless" sends the new goal to the node seamless_trajectory, which takes it over while the arm is moving.
"cancel" cancels the goal of WMX R2, waits until the arm stands still, and sends the new one.
"overwrite" sends the new goal to WMX R2 while the old one is still running.

Start "./launch.sh arm" first, and "ros2 run wmx_r2_observe seamless_trajectory" for "seamless".
Simulation only: nothing here checks for collisions.
"""
import subprocess
import sys
import time

import numpy as np
import rclpy
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.duration import Duration
from trajectory_msgs.msg import JointTrajectoryPoint

from kinematics import flange, solve
from move_arm import A, B, NAMES, READY, by_joints, client, current, node, smooth

C = np.array([0.42, -0.20, 0.12])  # Flange position [m].
FIRST, SECOND = 3.0, 1.8  # Seconds from A to B, and to C.


def start(action, points):
    """Send a goal of (seconds, angles) and wait until it is accepted."""
    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = NAMES
    goal.trajectory.points = [JointTrajectoryPoint(
        positions=[float(a) for a in angles], time_from_start=Duration(seconds=seconds).to_msg()) for seconds, angles in points]
    accepted = action.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, accepted)
    if not accepted.result().accepted:
        raise SystemExit('The goal was rejected')
    return accepted.result()


def result(handle):
    finished = handle.get_result_async()
    rclpy.spin_until_future_complete(node, finished)
    return finished.result()


def curve(goal, seconds):
    """31 points from here to the goal, because WMX R2 needs the shape and the first point."""
    here = current()
    return [(t * seconds, here + (goal - here) * smooth(t)) for t in np.linspace(0, 1, 31)]


if __name__ == '__main__':
    mode, busy, delay = sys.argv[1:] + ['seamless', '0', '1.2'][len(sys.argv) - 1:]
    if mode not in ('seamless', 'cancel', 'overwrite'):
        raise SystemExit(__doc__)
    down = flange(READY)[1]
    a, b, c = (solve(place, down, READY) for place in (A, B, C))
    client.wait_for_server()
    action = client
    if mode == 'seamless':
        action = ActionClient(node, FollowJointTrajectory, '/seamless/follow_joint_trajectory')
        action.wait_for_server()
    by_joints(a, count=31)
    programs = [subprocess.Popen([sys.executable, '-c', 'while True: pass']) for _ in range(int(busy))]
    try:
        first = start(action, [(FIRST, b)] if mode == 'seamless' else curve(b, FIRST))
        time.sleep(float(delay))
        asked = time.monotonic()
        if mode == 'seamless':
            second = start(action, [(SECOND, c)])
        else:
            if mode == 'cancel':
                rclpy.spin_until_future_complete(node, first.cancel_goal_async())
                result(first)
            second = start(action, curve(c, SECOND))
        end = result(second)
        print(f'{mode}, {busy} busy programs: error_code {end.result.error_code} {end.result.error_string}, {time.monotonic() - asked:.2f} s after the change')
        old = result(first)
        print(f'first goal: status {old.status}, error_code {old.result.error_code} {old.result.error_string}')
    finally:
        for program in programs:
            program.kill()
    print('distance to C [mm]', (np.linalg.norm(flange(current())[0] - C) * 1000).round(3))
    time.sleep(1)
    by_joints(np.zeros(6), count=31)
