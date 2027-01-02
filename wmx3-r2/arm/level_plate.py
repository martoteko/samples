"""Carry a plate around a box with MoveIt 2, and keep the plate level on the way.

Usage: python3 level_plate.py [largest tilt in degrees] [attempts] [tests]
The defaults are 5, 4 and 0. With a tilt of 0, MoveIt 2 may tilt the plate as it likes. MoveIt 2 runs as many searches as attempts at the
same time, and may join parts of what they find. With a number of tests, the arm only goes to the start, and the program prints how long the plans
take and how much they tilt the plate. Without it, the arm carries the plate.
Start "./launch.sh arm" and "ros2 launch arm/moveit/moveit.launch.py" first. Simulation only: nothing holds the plate.
"""
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Pose
from moveit_msgs.msg import AttachedCollisionObject, CollisionObject, Constraints, MoveItErrorCodes, OrientationConstraint, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene
from shape_msgs.msg import SolidPrimitive

from avoid_box import BOX_CENTER, BOX_SIZE, add_box, avoid, call, mover, remove_box, request_to, scene_client
from kinematics import flange, solve
from move_arm import A, B, READY, node

MARGIN = 0.03  # Around the box, for MoveIt 2 [m].
PLATE_SIZE, PLATE_CENTER = [0.12, 0.12, 0.02], [0.0, 0.0, 0.03]  # In the frame of the flange [m].


def hold_plate(hold=True):
    """Tell MoveIt 2 that the arm holds the plate. From then on, the plate must not touch anything either."""
    plate = AttachedCollisionObject(link_name='Link6', touch_links=['Link6'])
    plate.object.id = 'plate'
    plate.object.header.frame_id = 'Link6'
    plate.object.operation = CollisionObject.ADD if hold else CollisionObject.REMOVE
    plate.object.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=PLATE_SIZE)]
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = PLATE_CENTER
    plate.object.primitive_poses = [pose]
    scene = PlanningScene(is_diff=True)
    scene.robot_state.is_diff = True
    scene.robot_state.attached_collision_objects = [plate]
    call(scene_client, ApplyPlanningScene.Request(scene=scene))
    if not hold:
        remove_box('plate')  # MoveIt 2 puts it down where it is.


def level(tilt):
    """The flange points down, as in READY, with at most this tilt in radians. It may turn around the vertical axis."""
    rule = OrientationConstraint(link_name='Link6', weight=1.0)
    rule.header.frame_id = 'Link0'
    rule.orientation.x, rule.orientation.w = 1.0, 0.0  # Half a turn around x: down.
    # MoveIt 2 checks the two axes one by one, so a tilt between them can be larger by the square root of 2.
    rule.absolute_x_axis_tolerance = rule.absolute_y_axis_tolerance = tilt / np.sqrt(2)
    rule.absolute_z_axis_tolerance = 2 * np.pi
    return Constraints(orientation_constraints=[rule])


def tilt_of(angles):
    """Between the axis of the flange and straight down [deg]."""
    return np.degrees(np.arccos(np.clip(-flange(angles)[1][2, 2], -1, 1)))


def carry(goal, tilt, attempts, move=True):
    """Plan, and let MoveIt 2 send the trajectory to WMX R2. Returns the trajectory, or None without one."""
    request = request_to(goal)
    request.planning_options.plan_only = not move
    request.request.num_planning_attempts = attempts
    if tilt:
        request.request.path_constraints = level(np.radians(tilt))
    accepted = mover.send_goal_async(request)
    rclpy.spin_until_future_complete(node, accepted)
    finished = accepted.result().get_result_async()
    rclpy.spin_until_future_complete(node, finished)
    result = finished.result().result
    return result.planned_trajectory.joint_trajectory if result.error_code.val == MoveItErrorCodes.SUCCESS else None


def to_start():
    """Take the plate, go to the start, and tell MoveIt 2 about the box. Returns the joint angles of the goal."""
    mover.wait_for_server()
    down = flange(READY)[1]
    a, b = solve(A, down, READY), solve(B, down, READY)
    a[0] += 1.1  # Farther from the box than A.
    add_box('floor', [2, 2, 0.02], [0, 0, -0.02])
    add_box('box', BOX_SIZE, BOX_CENTER)
    remove_box('box')  # It is not there on the way to the start.
    hold_plate()
    avoid(a)
    add_box('box', BOX_SIZE + 2 * MARGIN, BOX_CENTER)
    return b


def show(name, values, digits):
    print(f'{name}: {min(values):.{digits}f} to {max(values):.{digits}f}, median {np.median(values):.{digits}f}')


if __name__ == '__main__':
    tilt, attempts, count = (kind(text) for kind, text in zip((float, int, int), sys.argv[1:] + ['5', '4', '0'][len(sys.argv) - 1:]))
    b = to_start()
    waits, seconds, tilts = [], [], []
    while len(waits) < (count or 20):
        begin = time.time()
        path = carry(b, tilt, attempts, move=not count)
        waits.append(time.time() - begin)
        if path:
            times = np.array([p.time_from_start.sec + p.time_from_start.nanosec / 1e9 for p in path.points])
            angles = np.array([p.positions for p in path.points])
            fine = np.arange(0, times[-1], 0.01)
            seconds.append(times[-1])
            tilts.append(max(tilt_of(q) for q in np.array([np.interp(fine, times, column) for column in angles.T]).T))
            if not count:
                print(f'{len(waits)} plans, {times[-1]:.2f} s, up to {tilts[-1]:.1f} deg')
                break
    if count:
        print(f'{len(seconds)} of {count} plans')
        show('planning [s]', waits, 2)
        if seconds:
            show('motion [s]', seconds, 2)
            show('largest tilt [deg]', tilts, 1)
            print(f'{sum(t <= 5 for t in tilts)} within 5 deg')
    remove_box('box')
    hold_plate(False)
