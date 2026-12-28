"""Write /joint_states to a CSV file, from the first motion until two seconds without motion.

Usage: python3 record_joints.py <new CSV file>
"""
import csv
import sys

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

NAMES = [f'joint{i}' for i in range(1, 7)]
rows, moved = [], None


def receive(message):
    global moved
    seconds = message.header.stamp.sec + message.header.stamp.nanosec / 1e9
    angles = [dict(zip(message.name, message.position))[name] for name in NAMES]
    if rows and max(abs(a - b) for a, b in zip(angles, rows[-1][1:])) > 1e-6:
        moved = seconds
    if moved is None:
        rows.clear()  # Keep only the last sample before the motion.
    rows.append([seconds, *angles])
    if moved and seconds - moved > 2:
        raise SystemExit


with open(sys.argv[1], 'x', newline='') as f:
    rclpy.init()
    node = Node('record_joints')
    node.create_subscription(JointState, '/joint_states', receive, 100)
    print('recording', flush=True)
    try:
        rclpy.spin(node)
    except SystemExit:
        pass
    writer = csv.writer(f)
    writer.writerow(['seconds', *NAMES])
    writer.writerows([round(r[0] - rows[0][0], 4), *(round(a, 6) for a in r[1:])] for r in rows)
print(len(rows), 'samples')
