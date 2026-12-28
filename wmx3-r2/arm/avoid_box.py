"""Move the arm around a box that stands between A and B, with MoveIt 2.

Usage: python3 avoid_box.py [margin around the box in meters] [seconds to average] [round trips]
The defaults are 0.03, 0 and 0. Without averaging, MoveIt 2 sends its trajectory to WMX R2 by itself.
With round trips, the arm only goes around the box, that many times from A to B and back.
Start "./launch.sh arm" and "ros2 launch arm/moveit/moveit.launch.py" first. Simulation only: the first move goes through the box.
"""
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Pose
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import CollisionObject, Constraints, JointConstraint, MoveItErrorCodes, PlanningScene, RobotState
from moveit_msgs.srv import ApplyPlanningScene, GetStateValidity
from rclpy.action import ActionClient
from shape_msgs.msg import SolidPrimitive

from kinematics import flange, solve
from move_arm import A, B, NAMES, READY, current, in_a_line, node, send, smooth

BOX_SIZE, BOX_CENTER = np.array([0.10, 0.10, 0.35]), np.array([0.40, 0.05, 0.175])
mover = ActionClient(node, MoveGroup, '/move_action')
scene_client = node.create_client(ApplyPlanningScene, '/apply_planning_scene')
validity_client = node.create_client(GetStateValidity, '/check_state_validity')


def call(client, request):
    client.wait_for_service()
    answer = client.call_async(request)
    rclpy.spin_until_future_complete(node, answer)
    return answer.result()


def add_box(name, size, center):
    """Tell MoveIt 2 about an obstacle. Without this, it does not know that anything is there."""
    box = CollisionObject(id=name, operation=CollisionObject.ADD)
    box.header.frame_id = 'Link0'  # The base of the arm.
    box.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[float(s) for s in size])]
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = (float(c) for c in center)
    box.primitive_poses = [pose]
    scene = PlanningScene(is_diff=True)
    scene.world.collision_objects = [box]
    call(scene_client, ApplyPlanningScene.Request(scene=scene))


def remove_box(name):
    """MoveIt 2 remembers every obstacle until it is removed, even after this program ends."""
    scene = PlanningScene(is_diff=True)
    scene.world.collision_objects = [CollisionObject(id=name, operation=CollisionObject.REMOVE)]
    scene.world.collision_objects[0].header.frame_id = 'Link0'
    call(scene_client, ApplyPlanningScene.Request(scene=scene))


def hits(angles):
    """Ask MoveIt 2 whether the arm touches something at these joint angles."""
    state = RobotState()
    state.joint_state.name, state.joint_state.position = NAMES, [float(a) for a in angles]
    return not call(validity_client, GetStateValidity.Request(robot_state=state, group_name='arm')).valid


def average(plan, window):
    """Each point becomes the average of the last window seconds. Jumps in the acceleration turn into slopes."""
    times = np.array([p.time_from_start.sec + p.time_from_start.nanosec / 1e9 for p in plan.points])
    angles = np.array([p.positions for p in plan.points])
    count = int(np.ceil((times[-1] + window) / 0.05)) + 1
    points = []
    for t in np.linspace(0, times[-1] + window, count):
        recent = np.linspace(t - window, t, 61)
        points.append((t, [np.interp(recent, times, angles[:, i]).mean() for i in range(6)]))
    return points


def request_to(goal, speed=1.0):
    """A request to MoveIt 2 for a move to these joint angles, at up to this speed in rad/s."""
    request = MoveGroup.Goal()
    request.request.group_name = 'arm'
    request.request.allowed_planning_time = 5.0
    request.request.max_velocity_scaling_factor = speed / 2.0  # The limits in moveit.launch.py are 2 rad/s and 2 rad/s^2.
    request.request.max_acceleration_scaling_factor = 0.5
    request.request.goal_constraints = [Constraints(joint_constraints=[
        JointConstraint(joint_name=name, position=float(angle), tolerance_above=1e-4, tolerance_below=1e-4, weight=1.0)
        for name, angle in zip(NAMES, goal)])]
    return request


def avoid(goal, window=0.0, speed=1.0):
    """Let MoveIt 2 plan a move to these joint angles. MoveIt 2 sends it to WMX R2, or we do after averaging it."""
    if np.abs(np.subtract(current(), goal)).max() < 0.001:
        return  # Already there. WMX3 does not accept a trajectory of one or two points.
    request = request_to(goal, speed)
    request.planning_options.plan_only = window > 0
    for attempt in range(1, 21):  # A plan can fail the last check for collisions. The next one is different.
        accepted = mover.send_goal_async(request)
        rclpy.spin_until_future_complete(node, accepted)
        finished = accepted.result().get_result_async()
        rclpy.spin_until_future_complete(node, finished)
        result = finished.result().result
        if result.error_code.val == MoveItErrorCodes.SUCCESS:
            plan = result.planned_trajectory.joint_trajectory
            last = plan.points[-1].time_from_start
            print(f'plan {attempt}: {len(plan.points)} points, {last.sec + last.nanosec / 1e9:.2f} s')
            if window > 0:
                points = average(plan, window)
                if any(hits(angles) for _, angles in points):
                    continue
                send(points)
            return
        if result.error_code.val != MoveItErrorCodes.INVALID_MOTION_PLAN and result.error_code.val != MoveItErrorCodes.FAILURE:
            raise SystemExit(f'MoveIt 2 error {result.error_code.val}')
    raise SystemExit('No plan')


if __name__ == '__main__':
    margin, window, trips = [float(text) for text in sys.argv[1:] + ['0.03', '0', '0'][len(sys.argv) - 1:]]
    mover.wait_for_server()
    down = flange(READY)[1]
    a, b = solve(A, down, READY), solve(B, down, READY)
    add_box('floor', [2, 2, 0.02], [0, 0, -0.02])

    add_box('box', BOX_SIZE, BOX_CENTER)
    line = [a]
    for t in np.linspace(0, 1, 31)[1:]:
        line.append(solve(A + (B - A) * smooth(t), down, line[-1]))
    print('The straight line hits the box at', sum(hits(angles) for angles in line), 'of', len(line), 'points')

    add_box('box', BOX_SIZE + 2 * margin, BOX_CENTER)
    avoid(a, window)
    time.sleep(0.3)
    if trips == 0:
        in_a_line(B)  # WMX R2 does not know about the box.
        avoid(a, window)
        time.sleep(0.3)
    for goal in [b, a] * int(trips):
        avoid(goal, window)
        time.sleep(0.3)
    avoid(np.zeros(6), window)
