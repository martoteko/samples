"""The arm and the table follow the same star, diamond, and circle (shapes.py).

Usage: python3 draw_shapes.py          one trajectory for the 8 axes        (kind:=table)
       python3 draw_shapes.py split    two trajectories sent at the same time (kind:=table-split)
It moves to the start, waits three seconds for the recorder, and draws.
"""
import sys
import time

import rclpy

from goals import Sender
from shapes import NAMES, plan

seconds, rows = plan()
if sys.argv[1:] == ["split"]:
    joints, rows = {"arm": NAMES[:6], "table": NAMES[6:]}, {"arm": rows[:, :6], "table": rows[:, 6:]}
else:
    controller = "movensys_manipulator_arm_controller"
    joints, rows = {controller: NAMES}, {controller: rows}
rclpy.init()
sender = Sender(joints)
sender.to_start(rows)
print("ready", flush=True)
time.sleep(3)
sender.send(seconds, rows)
