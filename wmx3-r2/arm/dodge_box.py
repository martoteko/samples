"""Put a box in the way while the arm moves, and go around it without a stop.

Usage: python3 dodge_box.py [seconds from the start of the motion to the box] [flow | stop] [budget in seconds] [busy programs]
The defaults are 1.2, flow, 0.3 and 0. The box is at the same place every time. "stop" brakes first and plans then.

The arm stays on its trajectory while MoveIt 2 plans from the place where the arm will be after the budget. The new trajectory begins
there, with the speed of the arm. Before it plans, the program sends a trajectory that brakes at that time. A plan that is ready and
free of the box in time takes its place. Without one, the arm brakes, even if this program is late, and plans again from the stop.
Start "./launch.sh arm", "ros2 launch arm/moveit/moveit.launch.py" and "ros2 run wmx_r2_observe seamless_trajectory" first.
Simulation only: the arm can go through the box.
"""
import subprocess
import sys
import time

import numpy as np
import rclpy
from control_msgs.action import FollowJointTrajectory
from moveit_msgs.msg import MoveItErrorCodes, RobotState
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.time import Time
from trajectory_msgs.msg import JointTrajectoryPoint

from avoid_box import BOX_CENTER, BOX_SIZE, add_box, avoid, hits, mover, remove_box, request_to
from kinematics import flange, solve
from move_arm import A, B, NAMES, READY, current, node

MARGIN = 0.03  # Around the box, for MoveIt 2 [m].
LEAD = 0.1  # A new goal or a cancel is sent this long before it must take effect [s]. 0.05 s of motion waits in the engine.
SPEED, TURN = 1.05, 2.0  # Limits of the piece that joins the two trajectories [rad/s], [rad/s^2]. MoveIt 2 plans with 1 and 1.
BRAKE = 2.0  # cancel_deceleration in seamless_trajectory.cpp [rad/s^2].
seamless = ActionClient(node, FollowJointTrajectory, '/seamless/follow_joint_trajectory')


class Curve:
    """Polynomials of degree 5 between (seconds, positions, velocities, accelerations), like those in seamless_trajectory.cpp."""
    def __init__(self, points):
        self.points = points
        self.times = np.array([p[0] for p in points])

    def at(self, t):
        t = np.clip(t, 0, self.times[-1])
        i = int(np.clip(np.searchsorted(self.times, t, side='right') - 1, 0, len(self.times) - 2))
        (t0, p, v, a), (t1, q, w, b) = self.points[i], self.points[i + 1]
        h, t = t1 - t0, t - t0
        d, dv, da = q - p - v * h - a * h * h / 2, w - v - a * h, b - a
        c = (10 * d - 4 * dv * h + da * h * h / 2) / h**3, (-15 * d + 7 * dv * h - da * h * h) / h**4, (6 * d - 3 * dv * h + da * h * h / 2) / h**5
        return (p + t * (v + t * (a / 2 + t * (c[0] + t * (c[1] + t * c[2])))),
                v + t * (a + t * (3 * c[0] + t * (4 * c[1] + t * 5 * c[2]))),
                a + t * (6 * c[0] + t * (12 * c[1] + t * 20 * c[2])))


def wait(future, until=None):
    """Wait for an answer, or until this time of the clock."""
    while not future.done():
        left = None if until is None else until - now()
        if left is not None and left <= 0:
            return None
        rclpy.spin_once(node, timeout_sec=left)
    return future.result()


def now():
    return node.get_clock().now().nanoseconds / 1e9


def plan(start, goal, until=None):
    """Ask MoveIt 2 for a trajectory between two sets of joint angles. None: no plan, or not before this time."""
    request = request_to(goal)
    request.planning_options.plan_only = True
    request.request.start_state = RobotState()
    request.request.start_state.joint_state.name = NAMES
    request.request.start_state.joint_state.position = [float(a) for a in start]
    accepted = wait(mover.send_goal_async(request), until)
    answer = accepted and wait(accepted.get_result_async(), until)
    if not answer or answer.result.error_code.val != MoveItErrorCodes.SUCCESS:
        return None
    points = [(p.time_from_start.sec + p.time_from_start.nanosec / 1e9, *(np.array(x) for x in (p.positions, p.velocities, p.accelerations)))
              for p in answer.result.planned_trajectory.joint_trajectory.points]
    points[-1] = (*points[-1][:2], np.zeros(6), np.zeros(6))  # MoveIt 2 leaves the deceleration in the last point.
    if points[-1][0] - points[-2][0] < 0.05:  # The last step can be shorter than a cycle.
        del points[-2]
    return Curve(points)


def join(state, path, pace=1.0):
    """MoveIt 2 begins at rest, but the arm is moving. Leave out the beginning, and reach the rest of the path at its speed.
    With a pace of 2, everything is twice as fast, with four times the acceleration."""
    p, v, a = state
    q, w, b = (np.array([point[k] for point in path.points[1:-1]])[:, None] for k in (1, 2, 3))
    h = np.arange(0.2, 2.0, 0.05)[:, None] / pace  # All points of the path with all these times.
    d, dv, da = q - p - v * h - a * h * h / 2, w - v - a * h, b - a
    c3, c4, c5 = 10 * d - 4 * dv * h + da * h * h / 2, -15 * d + 7 * dv * h - da * h * h, 6 * d - 3 * dv * h + da * h * h / 2
    x = np.linspace(0, 1, 21)[:, None, None, None]
    speed = np.abs(v + x * (a * h + x * (3 * c3 + x * (4 * c4 + x * 5 * c5)) / h)).max(axis=(0, 3))
    turn = np.abs(a + x * (6 * c3 + x * (12 * c4 + x * 20 * c5)) / h**2).max(axis=(0, 3))
    good = (speed < SPEED * pace) & (turn < TURN * pace**2)
    found = []
    for i, k in zip(*np.nonzero(good & (np.cumsum(good, axis=1) == 1))):  # The shortest time for each point.
        seconds, rest = float(h[k, 0]), path.points[i + 1:]
        found.append(Curve([(0.0, *state)] + [(point[0] - rest[0][0] + seconds, *point[1:]) for point in rest]))
    for new in sorted(found, key=lambda curve: curve.times[-1]):
        if free(new, new.times[1]):  # MoveIt 2 has checked the rest.
            return new
    return None


def free(curve, seconds=None):
    """Ask MoveIt 2 whether the arm stays outside the box and its margin. The middle comes first, because it is hit most often."""
    times = np.linspace(0, seconds or curve.times[-1], int(np.ceil((seconds or curve.times[-1]) / 0.05)) + 1)
    return not any(hits(curve.at(t)[0]) for t in sorted(times, key=lambda t: abs(t - times[-1] / 2)))


def brake(state, pace=1.0):
    """How seamless_trajectory slows down after a cancel."""
    seconds = max(0.1, 1.5 * np.abs(state[1]).max() / (BRAKE * pace**2) + 0.05 / pace)
    return Curve([(0.0, *state), (seconds, state[0] + state[1] * seconds / 2, np.zeros(6), np.zeros(6))])


def send(curve, begin=None):
    """Let the arm go over to this trajectory at this time of the clock, or at once. None: the node did not accept it."""
    goal = FollowJointTrajectory.Goal()
    if begin is not None:
        goal.trajectory.header.stamp = Time(seconds=int(begin), nanoseconds=int(begin % 1 * 1e9)).to_msg()
    goal.trajectory.joint_names = NAMES
    for seconds, p, v, a in curve.points[1:]:
        goal.trajectory.points.append(JointTrajectoryPoint(
            positions=p.tolist(), velocities=v.tolist(), accelerations=a.tolist(), time_from_start=Duration(seconds=float(seconds)).to_msg()))
    handle = wait(seamless.send_goal_async(goal))
    return handle if handle.accepted else None


def brake_now(at, handle, lead=LEAD, pace=1.0):
    """Brake as soon as the node accepts it. at(t) is the state of the arm at this time of the clock. Returns the trajectory, its begin and its handle."""
    for _ in range(3):
        begin = now() + lead
        curve = brake(at(begin), pace)
        accepted = send(curve, begin)
        if accepted:
            return curve, begin, accepted
    wait(handle.cancel_goal_async())  # Then the node brakes without a trajectory from here.
    raise SystemExit('The node rejected the trajectories that brake, so the goal was cancelled')


def dodge(old, begin, goal, budget):
    """Go over to a new trajectory on the way. Returns the last trajectory that was accepted, and True if it leads to
    the goal, False if it brakes after the budget, or None if the arm must brake at once."""
    switch = now() + budget
    state = old.at(switch - begin)
    stop = brake(state)
    handle = send(stop, switch)  # Before anything that takes time. The arm now brakes at the latest after the budget.
    if handle is None or not free(stop):
        print('too close to go on while planning')
        return handle, None
    shortest, tries = None, 0
    while now() < switch - LEAD:  # Every plan of MoveIt 2 is different. Use the time to find a short one.
        path = plan(state[0], goal, switch - LEAD)
        new = path and join(state, path)
        tries += 1
        if new and (shortest is None or new.times[-1] < shortest):
            accepted = send(new, switch)  # At once. It takes the place of the one before.
            if accepted:
                handle, shortest = accepted, new.times[-1]
            print(f'plan {tries}: {budget - (switch - now()):.3f} s after the box, {new.times[-1]:.2f} s to the goal{"" if accepted else ", too late"}')
    print(f'{tries} plans')
    return handle, shortest is not None


def leave(goal, budget):
    """The arm stands still. Plan from here, with a smaller margin if the arm is inside it."""
    here = current()
    for margin in np.arange(MARGIN, -0.001, -0.005):
        add_box('box', BOX_SIZE + 2 * margin, BOX_CENTER)
        if not hits(here):
            break
    else:
        raise SystemExit('The arm is in the box')
    until, paths = now() + budget, []
    while now() < until or not paths:
        paths += filter(None, [plan(here, goal)])
    print(f'margin {margin * 1000:.0f} mm, {len(paths)} good plans from the stop')
    return send(min(paths, key=lambda path: path.times[-1]))


def run(goal, delay, mode, budget):
    old = plan(current(), goal)
    begin = now() + 0.2
    handle = send(old, begin)
    if handle is None:
        raise SystemExit('The first goal was rejected')
    time.sleep(max(0, begin + delay - now()))
    appeared = now()
    add_box('box', BOX_SIZE + 2 * MARGIN, BOX_CENTER)
    print(f'box at {appeared - begin:.3f} s, MoveIt 2 knows after {now() - appeared:.3f} s')
    new, going = dodge(old, begin, goal, budget) if mode == 'flow' else (None, None)
    print('without a stop' if going else 'stop')
    if not going:
        new = new or handle
        if going is None:
            wait(new.cancel_goal_async())
        wait(new.get_result_async())
        new = leave(goal, budget)
    code = wait(new.get_result_async()).result.error_code
    print(f'error_code {code}, {now() - appeared:.2f} s from the box to the goal')


if __name__ == '__main__':
    delay, mode, budget, busy = sys.argv[1:] + ['1.2', 'flow', '0.3', '0'][len(sys.argv) - 1:]
    if mode not in ('flow', 'stop'):
        raise SystemExit(__doc__)
    mover.wait_for_server()
    seamless.wait_for_server()
    down = flange(READY)[1]
    a, b = solve(A, down, READY), solve(B, down, READY)
    a[0] += 1.1  # Farther from the box than A.
    add_box('floor', [2, 2, 0.02], [0, 0, -0.02])
    add_box('box', BOX_SIZE, BOX_CENTER)
    remove_box('box')
    avoid(a)
    time.sleep(1)
    programs = [subprocess.Popen([sys.executable, '-c', 'while True: pass']) for _ in range(int(busy))]
    try:
        run(b, float(delay), mode, float(budget))
    finally:
        for program in programs:
            program.kill()
