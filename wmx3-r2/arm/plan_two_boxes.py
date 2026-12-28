"""Ask MoveIt 2 many times for a plan from A to B past the two boxes of two_boxes.py, and write where the hand would pass them.

Usage: python3 plan_two_boxes.py <new CSV file> [plans for each space]
The default is 40 plans. The arm does not move.
Start "./launch.sh arm" and "ros2 launch arm/moveit/moveit.launch.py" first. Simulation only.
"""
import csv
import sys

import numpy as np
import rclpy
from moveit_msgs.msg import MoveItErrorCodes, RobotState

from avoid_box import BOX_CENTER, BOX_SIZE, add_box, hits, mover, remove_box, request_to
from kinematics import flange, solve
from move_arm import A, B, NAMES, READY, node
from two_boxes import MARGIN, add_boxes


def plan(start, goal):
    """Joint angles at each point of a new plan, or None if it failed."""
    request = request_to(goal)
    request.planning_options.plan_only = True
    state = RobotState()
    state.joint_state.name, state.joint_state.position = NAMES, [float(a) for a in start]
    request.request.start_state = state
    accepted = mover.send_goal_async(request)
    rclpy.spin_until_future_complete(node, accepted)
    finished = accepted.result().get_result_async()
    rclpy.spin_until_future_complete(node, finished)
    result = finished.result().result
    if result.error_code.val != MoveItErrorCodes.SUCCESS:
        return None
    return np.array([p.positions for p in result.planned_trajectory.joint_trajectory.points])


def passes(angles):
    """x and z of the hand each time it is beside the center of the boxes [m]."""
    fine = np.vstack([np.linspace(p, q, 6)[:-1] for p, q in zip(angles, angles[1:])] + [angles[-1:]])
    tips = np.array([flange(a)[0] for a in fine])
    return tips[np.flatnonzero(np.diff(np.sign(tips[:, 1] - BOX_CENTER[1])))][:, [0, 2]]


def side(points, space):
    low, left, right = BOX_SIZE[2], BOX_CENTER[0] - BOX_SIZE[0] / 2, BOX_CENTER[0] + BOX_SIZE[0] / 2
    if all(left <= x <= right and low <= z <= low + space for x, z in points):
        return 'between'
    return 'near side' if all(x < left for x, _ in points) else 'other'


if __name__ == '__main__':
    if len(sys.argv) not in (2, 3):
        raise SystemExit(__doc__)
    count = int(sys.argv[2]) if len(sys.argv) == 3 else 40
    mover.wait_for_server()
    down = flange(READY)[1]
    a, b = solve(A, down, READY), solve(B, down, READY)
    add_box('floor', [2, 2, 0.02], [0, 0, -0.02])
    with open(sys.argv[1], 'x', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['space_m', 'plan', 'x_m', 'z_m', 'path'])
        try:
            for space in (0.40, 0.35, 0.30, 0.25, 0.20, 0.16):
                add_boxes(space, MARGIN)
                if hits(a) or hits(b):
                    raise SystemExit('The arm touches a box at A or B')
                paths, failed = [], 0
                while len(paths) < count:
                    angles = plan(a, b)
                    if angles is None:
                        failed += 1
                        continue
                    points = passes(angles)
                    paths.append(side(points, space))
                    writer.writerow([space, len(paths), *(round(float(v), 3) for v in points[0]), paths[-1]])
                print(f'{space:.2f} m:', ', '.join(f'{name} {paths.count(name)}' for name in ('between', 'near side', 'other')), f'(failed {failed})', flush=True)
        finally:
            remove_box('upper box')
