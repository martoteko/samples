"""React to a box like a person: slow down first, go on as soon as there is a way, and keep looking for a better one.

Usage: python3 reflex_box.py [pace] [blind | wait | brake] [stay | search]
The defaults are 1, brake and search. With a pace of 2, the arm makes the same motion twice as fast, with four times the acceleration.
The box appears at the same place, when the arm is at the same place (0.8 s after the start with a pace of 1).

wait: go on for 0.3 s while MoveIt 2 plans. Brake only if there is no plan then, or at once if that would be too late. dodge_box.py does this, too.
blind: the same without the check whether it would be too late, to show why it is there.
brake: brake at once, and go over to the first plan as soon as it is ready.
stay: keep that plan until the goal.
search: keep asking MoveIt 2 for plans on the way, and go over to every one that arrives earlier.
Start the same programs as for dodge_box.py. Simulation only: the arm can go through the box.
"""
import sys
import time

import numpy as np

from avoid_box import BOX_CENTER, BOX_SIZE, add_box, avoid, hits, mover, remove_box
from dodge_box import LEAD, MARGIN, Curve, brake, brake_now, join, now, plan, seamless, send
from kinematics import flange, solve
from move_arm import A, B, READY, current

BUDGET = 0.3  # For "wait" [s].
SOON = 0.07  # The earliest change of the motion [s]. 0.05 s of motion waits in the engine.
CHANGE = 0.15  # From a plan to the time when the arm goes over to it [s]. Joining and checking take most of it.
GAIN = 0.1  # A new plan must arrive this much earlier [s].


class Arm:
    """The trajectory that the arm follows, and when it began."""
    def __init__(self, goal, pace):
        self.goal, self.pace, self.going = goal, pace, True
        self.curve, self.begin = self.plan(current()), now() + 0.2
        self.handle = send(self.curve, self.begin)
        if self.handle is None:
            raise SystemExit('The first goal was rejected')

    def end(self):
        return self.begin + self.curve.times[-1]

    def at(self, t):
        return self.curve.at(t - self.begin)

    def plan(self, start, until=None):
        path = plan(start, self.goal, until)
        return path and Curve([(t / self.pace, p, v * self.pace, a * self.pace**2) for t, p, v, a in path.points])

    def take(self, curve, begin, going):
        """Go over to this trajectory at this time. False: too late."""
        handle = None if now() > begin - SOON + 0.01 else send(curve, begin)
        if handle is None:
            return False
        self.curve, self.begin, self.handle, self.going = curve, begin, handle, going
        return True

    def brake(self, begin):
        return self.take(brake(self.at(begin), self.pace), begin, False)

    def join(self, path, begin):
        state = self.at(begin)
        return path if np.abs(state[1]).max() < 1e-3 and np.abs(path.points[0][1] - state[0]).max() < 1e-3 else join(state, path, self.pace)

    def brake_now(self, at=None):
        self.curve, self.begin, self.handle = brake_now(at or self.at, self.handle, SOON, self.pace)
        self.going = False

    def blocked(self, step=0.1):
        """Does the arm come too close to the box on this trajectory?"""
        return any(hits(self.at(t)[0]) for t in np.arange(max(self.begin, now()), self.end() + step / self.pace, step / self.pace))


def give_room(angles):
    """Less margin if the arm is inside it, so that it gets away."""
    for margin in np.arange(MARGIN, -0.001, -0.005):
        add_box('box', BOX_SIZE + 2 * margin, BOX_CENTER)
        if not hits(angles):
            return True
    return False


def wait_for_plans(arm, switch, careful):
    """Stay on the trajectory until this time, and take the best plan so far."""
    state, curve, begin = arm.at(switch), arm.curve, arm.begin
    if not arm.brake(switch):
        arm.brake_now()
        print('the node rejected the trajectory that brakes later')
        return
    if careful and arm.blocked(0.05):
        stop = arm.curve  # The check takes time, so this one may have begun already.
        arm.brake_now(lambda t: stop.at(t - switch) if t > switch else curve.at(t - begin))
        print('too close to go on while planning')
        return
    best = None
    while now() < switch - LEAD:
        path = arm.plan(state[0], switch - LEAD)
        new = path and join(state, path, arm.pace)
        if new and (best is None or new.times[-1] < best) and arm.take(new, switch, True):
            best = new.times[-1]
    time.sleep(max(0, switch - now()))


def first_plan(arm):
    """The arm brakes. Go over to the first plan as soon as it is ready."""
    while not arm.going:
        start = arm.at(now() + CHANGE)[0]
        if not give_room(start) and now() > arm.end():
            raise SystemExit('The arm is in the box')
        path = arm.plan(start)
        if path:
            switch = now() + CHANGE
            new = arm.join(path, switch)
            if new:
                arm.take(new, switch, True)


def search(arm):
    """Look for a trajectory that arrives earlier, until it is not worth it any more."""
    add_box('box', BOX_SIZE + 2 * MARGIN, BOX_CENTER)
    changes = tries = 0
    while arm.end() - now() > 1.0 / arm.pace:
        path = arm.plan(arm.at(now() + CHANGE)[0], arm.end())
        tries += 1
        if path:
            switch = now() + CHANGE
            new = arm.join(path, switch)
            if new and switch + new.times[-1] < arm.end() - GAIN:
                before = arm.end()
                if arm.take(new, switch, True):
                    changes += 1
                    print(f'  better by {before - arm.end():.2f} s')
    print(f'{tries} plans on the way, {changes} changes')


def run(goal, pace, first, then):
    arm = Arm(goal, pace)
    appears = arm.begin + 0.8 / pace
    time.sleep(max(0, appears - now()))
    add_box('box', BOX_SIZE + 2 * MARGIN, BOX_CENTER)
    if first in ('blind', 'wait'):
        wait_for_plans(arm, appears + BUDGET, first == 'wait')
    elif arm.blocked():
        arm.brake_now()
        print(f'brakes {arm.begin - appears:.3f} s after the box')
    first_plan(arm)
    print(f'goes over {arm.begin - appears:.3f} s after the box, {arm.end() - appears:.2f} s to the goal')
    if then == 'search':
        search(arm)
    time.sleep(max(0, arm.end() - now()))
    print(f'{arm.end() - appears:.2f} s from the box to the goal')


if __name__ == '__main__':
    pace, first, then = sys.argv[1:] + ['1', 'brake', 'search'][len(sys.argv) - 1:]
    if first not in ('blind', 'wait', 'brake') or then not in ('stay', 'search'):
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
    time.sleep(0.5)
    run(b, float(pace), first, then)
