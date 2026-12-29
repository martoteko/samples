"""Trace the spiral of trace_sphere.py on a sphere that is not where it should be, and correct the path with a distance sensor.

Usage: python3 follow_sphere.py [correct | plain] [busy programs]
The defaults are correct and 0.

"correct" lets seamless_trajectory follow the sensor during the spiral. "plain" sends the same path without the correction.

Start "./launch.sh arm", seamless_trajectory and distance_sensor first.
Simulation only: the sensor is not a real one, and nothing here checks for collisions.
"""
import subprocess
import sys
import time

import numpy as np
import rclpy
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.duration import Duration
from std_srvs.srv import SetBool
from trajectory_msgs.msg import JointTrajectoryPoint

from kinematics import flange, solve
from move_arm import NAMES, READY, by_joints, client, node, smooth
from sphere import CENTER, RADIUS, TOOL, lean, spiral

SPEED = 0.04  # [m/s]
LIFT = 0.02  # Between the tool and the sphere before and after the spiral [m].
MOVE, WAIT = 1.0, 1.0  # Seconds to go down or up, and to stand still before and after the spiral.
STEP, EVERY = 0.01, 10  # Seconds between two calculated points. Every 10th one is sent.


def path():
    """Seconds, joint angles, velocities and accelerations: down, wait, spiral, wait, up."""
    down = flange(READY)[1]
    total = spiral(SPEED)[1]
    before = MOVE + WAIT
    times = np.arange(0, np.ceil((total + 2 * before) / STEP / EVERY) * EVERY + 1) * STEP
    normals = spiral(SPEED, np.clip(times - before, 0, total))[0]
    lifts = LIFT * (1 - smooth(np.clip(times / MOVE, 0, 1)) + smooth(np.clip((times - before - total - WAIT) / MOVE, 0, 1)))
    seed, angles = solve(CENTER + (RADIUS + TOOL) * np.array([0, 0, 1]), down, READY), []
    for normal, lift in zip(normals, lifts):
        orientation = lean(normal, down)
        seed = solve(CENTER + (RADIUS + lift) * normal - TOOL * orientation[:, 2], orientation, seed)
        angles.append(seed)
    return (*derive(times, angles), total)


def derive(times, angles):
    """Every 10th point, with the velocity and the acceleration of the joints."""
    velocities = np.gradient(angles, STEP, axis=0)
    velocities[[0, -1]] = 0
    accelerations = np.gradient(velocities, STEP, axis=0)
    accelerations[[0, -1]] = 0
    return times[::EVERY], np.array(angles)[::EVERY], velocities[::EVERY], accelerations[::EVERY]


def wait(future):
    rclpy.spin_until_future_complete(node, future)
    return future.result()


def run(name, times, angles, velocities, accelerations, total, correct, busy):
    """Send the path to seamless_trajectory, and switch the correction on for the spiral."""
    action = ActionClient(node, FollowJointTrajectory, '/seamless/follow_joint_trajectory')
    switch = node.create_client(SetBool, '/seamless/correct')
    client.wait_for_server()
    action.wait_for_server()
    switch.wait_for_service()
    by_joints(angles[0], count=31)
    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = NAMES
    goal.trajectory.points = [
        JointTrajectoryPoint(positions=a.tolist(), velocities=v.tolist(), accelerations=b.tolist(), time_from_start=Duration(seconds=float(t)).to_msg())
        for t, a, v, b in zip(times[1:], angles[1:], velocities[1:], accelerations[1:])]
    programs = [subprocess.Popen([sys.executable, '-c', 'while True: pass']) for _ in range(busy)]
    try:
        handle = wait(action.send_goal_async(goal))
        begin = time.monotonic()
        if not handle.accepted:
            raise SystemExit('The goal was rejected')
        if correct:
            for on, when in ((True, MOVE + 0.1), (False, MOVE + WAIT + total + 0.1)):
                time.sleep(max(0, begin + when - time.monotonic()))
                answer = wait(switch.call_async(SetBool.Request(data=on)))
                if not answer.success:
                    raise SystemExit(answer.message)
        end = wait(handle.get_result_async()).result
        print(f'{name}, {busy} busy programs: error_code {end.error_code} {end.error_string}')
    finally:
        for program in programs:
            program.kill()
    time.sleep(1)
    by_joints(np.zeros(6), count=31)


if __name__ == '__main__':
    mode, busy = sys.argv[1:] + ['correct', '0'][len(sys.argv) - 1:]
    if mode not in ('correct', 'plain'):
        raise SystemExit(__doc__)
    run(mode, *path(), mode == 'correct', int(busy))
