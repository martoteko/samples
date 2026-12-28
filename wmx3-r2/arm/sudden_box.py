"""Put a box in the way while the arm moves from A to B on a trajectory from MoveIt 2.

Usage: python3 sudden_box.py <new CSV file> [seconds from the start of the motion to the box] [replan: 2, 1, or 0] [margin in meters] [speed limit in rad/s]
The defaults are 0.5, 2, 0.03 and 1.0.
0: MoveIt 2 only stops the arm. 1: MoveIt 2 plans again after the stop. 2: if the arm stopped inside the margin, also ask again with a smaller margin.
Start "./launch.sh arm" and "ros2 launch arm/moveit/moveit.launch.py" first. Simulation only: the arm can go through the box.
"""
import csv
import sys
import time

import numpy as np
import rclpy
from moveit_msgs.msg import CollisionObject, MoveItErrorCodes, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene
from sensor_msgs.msg import JointState

from avoid_box import BOX_CENTER, BOX_SIZE, add_box, avoid, call, hits, mover, request_to, scene_client
from kinematics import flange, solve
from move_arm import A, B, NAMES, READY, current, node

rows = []  # Time [s], joint angles [rad], and whether the box is there.
state = {'box': 0}


def receive(message):
    angles = dict(zip(message.name, message.position))
    rows.append([time.monotonic(), *(angles[name] for name in NAMES), state['box']])


def remove_box():
    scene = PlanningScene(is_diff=True)
    scene.world.collision_objects = [CollisionObject(id='box', operation=CollisionObject.REMOVE)]
    scene.world.collision_objects[0].header.frame_id = 'Link0'
    call(scene_client, ApplyPlanningScene.Request(scene=scene))


def wait_until(condition):
    while not condition():
        rclpy.spin_once(node, timeout_sec=0.1)


def shrink_and_move(goal, margin, speed):
    """MoveIt 2 does not plan from inside the margin. Make the margin just small enough for the arm to be outside."""
    for smaller in np.arange(margin - 0.005, -0.001, -0.005):
        add_box('box', BOX_SIZE + 2 * smaller, BOX_CENTER)
        if not hits(current()):
            print(f'margin {smaller:.3f} m')
            avoid(goal, speed=speed)
            return MoveItErrorCodes.SUCCESS
    return MoveItErrorCodes.START_STATE_IN_COLLISION  # The arm touches the box itself.


def move(goal, delay, replan, margin, speed=1.0):
    """Start a move that MoveIt 2 plans without the box, and add the box after the delay. Returns the MoveItErrorCodes value."""
    request = request_to(goal, speed)
    request.planning_options.replan = replan > 0
    request.planning_options.replan_attempts = 20
    rows.clear()
    state['box'] = 0
    accepted = mover.send_goal_async(request)
    wait_until(accepted.done)
    finished = accepted.result().get_result_async()
    wait_until(lambda: len(rows) > 1 and np.abs(np.subtract(rows[-1][1:7], rows[0][1:7])).max() > 1e-5)
    start = rows[-2][0]
    wait_until(lambda: time.monotonic() - start >= delay)
    state['box'] = 1
    add_box('box', BOX_SIZE + 2 * margin, BOX_CENTER)
    wait_until(finished.done)
    code = finished.result().result.error_code.val
    if replan == 2 and code == MoveItErrorCodes.START_STATE_IN_COLLISION:
        code = shrink_and_move(goal, margin, speed)
    end = time.monotonic() + 0.3
    wait_until(lambda: time.monotonic() > end)
    for row in rows:
        row[0] -= start
    return code


def save(path):
    with open(path, 'x', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['seconds', *NAMES, 'box'])
        writer.writerows([round(row[0], 4), *(round(a, 6) for a in row[1:7]), row[7]] for row in rows)


if __name__ == '__main__':
    path = sys.argv[1]
    delay, replan, margin, speed = [float(text) for text in sys.argv[2:] + ['0.5', '2', '0.03', '1.0'][len(sys.argv) - 2:]]
    mover.wait_for_server()
    node.create_subscription(JointState, '/joint_states', receive, 100)
    down = flange(READY)[1]
    a, b = solve(A, down, READY), solve(B, down, READY)
    add_box('floor', [2, 2, 0.02], [0, 0, -0.02])
    add_box('box', BOX_SIZE, BOX_CENTER)
    remove_box()
    avoid(a)
    time.sleep(0.3)
    print('MoveIt 2 error_code', move(b, delay, replan, margin, speed))
    save(path)
