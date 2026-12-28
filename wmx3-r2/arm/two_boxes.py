"""Move the arm from A to B past two boxes, one on the floor and one hanging above it, with MoveIt 2.

Usage: python3 two_boxes.py [space between the boxes in meters] [waypoint: 1 or 0] [round trips]
The defaults are 0.25, 1 and 0. With the waypoint, the hand goes to the middle of the space first.
With 0 round trips, the arm moves from A to B once.
Start "./launch.sh arm", "ros2 launch arm/moveit/moveit.launch.py", and "python3 arm/record_joints.py <CSV file>" first. Simulation only.
"""
import sys
import time

import numpy as np

from avoid_box import BOX_CENTER, BOX_SIZE, add_box, avoid, hits, mover, remove_box
from kinematics import flange, rotation, solve
from move_arm import A, B, READY

MARGIN, SECONDS, TOP = 0.03, 0.3, 1.0  # Around the boxes [m], to average [s], and the top of the upper box [m].
NEAR = np.radians([35, -5, -98, 104, 62, 0])  # Where to start looking for the joint angles at the waypoint.


def add_boxes(space, margin):
    low = BOX_SIZE[2]
    height = TOP - low - space
    add_box('box', BOX_SIZE + 2 * margin, BOX_CENTER)
    add_box('upper box', np.array([*BOX_SIZE[:2], height]) + 2 * margin, [*BOX_CENTER[:2], TOP - height / 2])


def middle(space, down):
    """Joint angles with the flange between the boxes. It points away from the base, because the arm is thinner that way."""
    outward = rotation(0, 0, 0.12) @ rotation(0, -np.pi / 2, 0) @ down
    return solve(np.array([BOX_CENTER[0] - 0.02, BOX_CENTER[1], BOX_SIZE[2] + space / 2]), outward, NEAR)


if __name__ == '__main__':
    space, waypoint, trips = [float(text) for text in sys.argv[1:] + ['0.25', '1', '0'][len(sys.argv) - 1:]]
    mover.wait_for_server()
    down = flange(READY)[1]
    a, b = solve(A, down, READY), solve(B, down, READY)
    add_box('floor', [2, 2, 0.02], [0, 0, -0.02])
    add_boxes(space, MARGIN)
    between = [middle(space, down)] if waypoint else []
    try:
        if any(hits(angles) for angles in [a, b, *between]):
            raise SystemExit('The arm touches a box at A, B, or the waypoint')
        avoid(a, SECONDS)
        time.sleep(0.3)
        for goal in [b, a] * int(trips) or [b]:
            for angles in [*between, goal]:
                avoid(angles, SECONDS)
            time.sleep(0.3)
    finally:
        remove_box('upper box')  # Otherwise it stays in the way of the other samples.
