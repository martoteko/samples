"""Two arms draw the star of mirror.py on both sides of a board (kind:=twin or twin-free).

Usage: python3 draw_mirror.py [cancel <seconds> | left | refused]
  cancel   cancels only the goal of the left arm after some seconds
  left     sends only the trajectory of the left arm
  refused  sends the right arm a trajectory without motion, which WMX3 refuses
It moves to the start, waits three seconds for the recorder, and draws.
"""
import sys
import time

import numpy as np
import rclpy

from goals import Sender
from mirror import plan

what = sys.argv[1] if len(sys.argv) > 1 else ""
rows = {}
for side in ("left", "right"):
    seconds, rows[side] = plan(side)
rclpy.init()
sender = Sender({side: [f"{side}_joint{i}" for i in range(1, 7)] for side in rows})
sender.to_start(rows)
print("ready", flush=True)
time.sleep(3)
if what == "left":
    del rows["right"]
elif what == "refused":
    rows["right"] = np.repeat(rows["right"][:1], len(seconds), axis=0)
sender.send(seconds, rows, float(sys.argv[2]) if what == "cancel" else None)
