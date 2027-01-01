"""Let a box come toward the arm while the arm moves, and keep looking at it.

Usage: python3 moving_box.py [speed of the box in m/s] [once | again | ahead] [seconds from the start of the motion to the box] [budget in seconds]
The defaults are 0.1, ahead, 0.8 and 0.3. The box appears at the place in dodge_box.py and moves along +y, toward the start of the arm.

once: look at the box when it appears, and never again.
again: look at it all the time. Plan again when the rest of the trajectory does not keep clear of the place where the box is now.
ahead: the same, but with the place where the box will be at each moment. The program knows the speed of the box.
Start the same programs as for dodge_box.py. Simulation only: the arm can go through the box.
"""
import sys
import time

import numpy as np

from avoid_box import BOX_CENTER, BOX_SIZE, add_box, avoid, hits, mover, remove_box
from dodge_box import LEAD, MARGIN, brake, brake_now, join, now, plan, seamless, send
from kinematics import flange, solve
from move_arm import A, B, READY, current

SWEEP = 1.0  # MoveIt 2 only knows boxes that stand still. "ahead" gives it all places of the box during this time [s].
SLACK = 0.005  # A trajectory on the way is good until it comes this far into the margin [m].
LOOK = 0.05  # Between two looks at the box, and between two checked points of a trajectory [s]. A check takes about 2 ms.


class Box:
    def __init__(self, speed, mode, appears):
        self.speed, self.mode, self.appears = speed, mode, appears

    def truth(self, t):
        return BOX_CENTER + [0, self.speed * (t - self.appears), 0]

    def expected(self, t):
        """Where the program believes that the box will be at this time of the clock."""
        return self.truth({'once': self.appears, 'again': min(t, now()), 'ahead': t}[self.mode])

    def place(self, begin, end, margin=MARGIN):
        """Tell MoveIt 2 about one box around all expected places between these times."""
        a, b = self.expected(begin), self.expected(end)
        add_box('box', BOX_SIZE + 2 * margin + np.abs(b - a), (a + b) / 2)


def clear(curve, begin, box, seconds=None, step=LOOK, margin=MARGIN):
    """Does the arm stay outside the box and its margin, for these seconds or for the rest of the trajectory?"""
    for t in np.arange(max(begin, now()), begin + (seconds or curve.times[-1]) + step, step):
        box.place(t, t, margin)
        if hits(curve.at(t - begin)[0]):
            return False
    return True


def shape(box, start, switch):
    """Give MoveIt 2 the box for a plan from here, and return the margin. The arm can be inside the margin. Then use less, so that it gets away."""
    for sweep, margin in [(SWEEP, MARGIN), (SWEEP / 2, MARGIN)] + [(0, m) for m in np.arange(MARGIN, -0.001, -0.005)]:
        box.place(switch, switch + sweep, margin)
        if not hits(start):
            break
    return margin


def run(goal, speed, mode, delay, budget):
    curve = plan(current(), goal)
    begin = now() + 0.2
    handle = send(curve, begin)
    if handle is None:
        raise SystemExit('The first goal was rejected')
    box = Box(speed, mode, begin + delay)
    time.sleep(max(0, box.appears - now()))
    going, rounds, margin = True, 0, MARGIN
    while not going or now() < begin + curve.times[-1]:
        if now() > box.appears + 30:
            raise SystemExit('The arm did not reach the goal')
        if going and clear(curve, begin, box, step=2 * LOOK, margin=max(0, margin - SLACK)):
            time.sleep(LOOK)
            continue
        rounds += 1
        switch = now() + budget
        state = curve.at(switch - begin)
        if going:  # First of all, a trajectory that brakes. A plan that is ready in time takes its place.
            old, old_begin, stop = curve, begin, brake(state)
            accepted = send(stop, switch)
            handle = accepted or handle
            if accepted and clear(stop, switch, box):
                curve, begin = stop, switch
            else:  # Rejected, or too close to go on while planning.
                curve, begin, handle = brake_now(lambda t: stop.at(t - switch) if accepted and t > switch else old.at(t - old_begin), handle)
                switch = max(switch, begin + LEAD)
                state = curve.at(switch - begin)
                print(f'{now() - box.appears:.2f} s: brake at once{"" if accepted else ", because the node rejected the first trajectory"}')
            going = False
        shortest, tries = None, 0
        while now() < switch - LEAD:
            room = shape(box, state[0], switch)
            path = plan(state[0], goal, switch - LEAD)
            tries += 1
            if path is None:
                continue
            new = path if np.abs(state[1]).max() < 1e-3 else join(state, path)
            # Only the joining piece is checked here, to save time. The next look checks the rest.
            if new and (shortest is None or new.times[-1] < shortest) and clear(new, switch, box, new.times[1], margin=room):
                accepted = send(new, switch)
                if accepted:
                    curve, begin, handle, going, shortest, margin = new, switch, accepted, True, new.times[-1], room
        print(f'{now() - box.appears:.2f} s: {tries} plans, {"none in time" if shortest is None else f"{shortest:.2f} s to the goal, margin {margin * 1000:.0f} mm"}')
        time.sleep(max(0, switch - now()))  # The node keeps one trajectory that waits.
    print(f'{rounds} times planned, {begin + curve.times[-1] - box.appears:.2f} s from the box to the goal')


if __name__ == '__main__':
    speed, mode, delay, budget = sys.argv[1:] + ['0.1', 'ahead', '0.8', '0.3'][len(sys.argv) - 1:]
    if mode not in ('once', 'again', 'ahead'):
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
    run(b, float(speed), mode, float(delay), float(budget))
