"""Trace the spiral of trace_sphere.py and switch an output on and off every 60 degrees around the sphere, like a dispenser.

Usage: python3 dispense_sphere.py [engine | clock | feedback] [busy programs]
The defaults are engine and 0. The output is 1.0.

"engine" reserves all switches in the WMX3 engine before the start. Run "ros2 run wmx_r2_observe path_output" for it.
"clock" calls the service /wmx/io/set_out_bit of WMX R2 at the right times after the start.
"feedback" calls the same service when /joint_states shows that the tool has reached the place.

Start "./launch.sh arm" first. Simulation only: there is no force sensor, and nothing here checks for collisions.
"""
import subprocess
import sys
import threading
import time

import numpy as np
import rclpy
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.duration import Duration
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint
from wmx_r2_message.srv import SetIoBit

from dispense_plan import SPEED, sector, switches
from move_arm import NAMES, by_joints, client, node, send
from sphere import CENTER, spiral, tool
from trace_sphere import LIFT, along_tool, path


def goal(names, points):
    message = FollowJointTrajectory.Goal()
    message.trajectory.joint_names = names
    message.trajectory.points = [JointTrajectoryPoint(
        positions=[float(p) for p in positions], time_from_start=Duration(seconds=seconds).to_msg()) for seconds, positions in points]
    return message


def begin(action, message):
    """Send a goal and wait until it is accepted. Returns the future of the result."""
    accepted = action.send_goal_async(message)
    rclpy.spin_until_future_complete(node, accepted)
    if not accepted.result().accepted:
        raise SystemExit('The goal was rejected')
    return accepted.result().get_result_async()


def write(on):
    """Ask WMX R2 to switch the output, without waiting for the answer."""
    service.call_async(SetIoBit.Request(addr=1, bit=0, data=int(on)))


def by_clock(plan, start):
    for seconds, on in plan:
        time.sleep(max(0, start + seconds - time.monotonic()))
        write(on)


def by_feedback(message):
    angles = dict(zip(message.name, message.position))
    now = sector(tool([angles[name] for name in NAMES])[0] - CENTER)
    if now != by_feedback.last:
        by_feedback.last = now
        write(now % 2 == 0)


if __name__ == '__main__':
    mode, busy = sys.argv[1:] + ['engine', '0'][len(sys.argv) - 1:]
    if mode not in ('engine', 'clock', 'feedback'):
        raise SystemExit(__doc__)
    plan = switches()
    points = path('normal', 10, SPEED)
    approach, leave = along_tool(points[0][1], LIFT), along_tool(points[-1][1], LIFT)
    outputs = ActionClient(node, FollowJointTrajectory, '/path_output/follow_joint_trajectory')
    service = node.create_client(SetIoBit, '/wmx/io/set_out_bit')
    client.wait_for_server()
    service.wait_for_service()
    if mode == 'engine':
        outputs.wait_for_server()
    by_joints(approach[0][1], count=31)
    programs = [subprocess.Popen([sys.executable, '-c', 'while True: pass']) for _ in range(int(busy))]
    try:
        send(approach)
        if mode == 'engine':
            switched = begin(outputs, goal(['output'], [(seconds, [on]) for seconds, on in plan]))
        if mode == 'feedback':
            by_feedback.last = sector(spiral(SPEED, np.zeros(1))[0])[0]
            node.create_subscription(JointState, '/joint_states', by_feedback, 1)
        finished = begin(client, goal(NAMES, points))
        if mode == 'clock':
            threading.Thread(target=by_clock, args=(plan, time.monotonic()), daemon=True).start()
        rclpy.spin_until_future_complete(node, finished)
        print('arm', finished.result().result.error_code, f' {len(plan)} switches, {busy} busy programs')
        if mode == 'engine':
            rclpy.spin_until_future_complete(node, switched)
            print('output', switched.result().result.error_code, switched.result().result.error_string)
    finally:
        for program in programs:
            program.kill()
    if mode == 'feedback':
        by_feedback.last = None
        node.destroy_subscription(next(s for s in node.subscriptions if s.callback is by_feedback))
    write(False)
    time.sleep(1)
    send([(1.0 - t, angles) for t, angles in reversed(leave)])
    by_joints(np.zeros(6), count=31)
