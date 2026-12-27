"""Move a six-axis arm (Dobot CR3A) in Simulation.

To A, to B by joint angles, back to A in a straight line, and upright again.

Usage: python3 move_arm.py [points on the straight line] [points by joint angles] [seconds between A and B]
The defaults are 31, 3 and 3.0.

Start "./launch.sh arm" first. Simulation only: nothing here checks for collisions.
"""
import sys
import time

import numpy as np
import rclpy
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

from kinematics import flange, solve

NAMES = [f'joint{i}' for i in range(1, 7)]
ACTION = '/movensys_manipulator_arm_controller/follow_joint_trajectory'
READY = np.radians([0, 0, -90, 0, 90, 0])  # The tool points down.
A, B = np.array([0.33, 0.25, 0.25]), np.array([0.33, -0.30, 0.25])  # Flange positions [m].

rclpy.init()
node = Node('move_arm')
client = ActionClient(node, FollowJointTrajectory, ACTION)
latest = {}
node.create_subscription(JointState, '/joint_states', lambda m: latest.update(zip(m.name, m.position)), 1)


def current():
    """The joint angles now, from the topic /joint_states."""
    latest.clear()
    while not latest:
        rclpy.spin_once(node)
    return np.array([latest[name] for name in NAMES])


def send(points):
    """Send one trajectory, a list of (seconds, six joint angles), and wait for the result."""
    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = NAMES
    for seconds, angles in points:
        goal.trajectory.points.append(JointTrajectoryPoint(
            positions=[float(a) for a in angles],
            time_from_start=Duration(seconds=seconds).to_msg()))
    accepted = client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, accepted)
    finished = accepted.result().get_result_async()
    rclpy.spin_until_future_complete(node, finished)
    code = finished.result().result.error_code
    print('error_code', code, ' degrees', np.degrees(current()).round(1))
    if code != 0:
        raise SystemExit(finished.result().result.error_string)
    time.sleep(0.5)


def smooth(t):
    """From 0 to 1 while t goes from 0 to 1. The speed and the acceleration are 0 at both ends."""
    return t**3 * (10 - 15 * t + 6 * t * t)


def by_joints(goal, seconds=3.0, count=3):
    """With three points: here, halfway, there. WMX3 fills in everything between them."""
    start = current()
    send([(t * seconds, start + (goal - start) * smooth(t)) for t in np.linspace(0, 1, count)])


def in_a_line(goal, seconds=3.0, count=31):
    """Points on a straight line of the flange, each converted to joint angles."""
    angles = current()
    start, down, _ = flange(angles)
    points = []
    for t in np.linspace(0, 1, count):
        angles = solve(start + (goal - start) * smooth(t), down, angles)
        points.append((t * seconds, angles))
    send(points)


if __name__ == '__main__':
    line_points, joint_points, duration = [
        kind(text) for kind, text in zip((int, int, float), sys.argv[1:] + ['31', '3', '3'][len(sys.argv) - 1:])]
    client.wait_for_server()
    down = flange(READY)[1]
    by_joints(solve(A, down, READY))
    by_joints(solve(B, down, READY), duration, joint_points)
    in_a_line(A, duration, line_points)
    by_joints(np.zeros(6))
