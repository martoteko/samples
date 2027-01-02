"""Sends trajectories to one or two WMX R2 controllers at the same time."""
import time

import numpy as np
import rclpy
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint


class Sender(Node):
    def __init__(self, controllers):
        """controllers: {action name: joint names}"""
        super().__init__("sync_sender")
        self.joints = controllers
        self.clients_by_name = {}
        for name in controllers:
            client = self.clients_by_name[name] = ActionClient(self, FollowJointTrajectory, f"/{name}/follow_joint_trajectory")
            if not client.wait_for_server(10):
                raise RuntimeError(f"No controller at /{name}")
        self.latest = {}
        self.create_subscription(JointState, "/joint_states", lambda m: self.latest.update(zip(m.name, m.position)), 1)

    def wait(self, future):
        rclpy.spin_until_future_complete(self, future)
        return future.result()

    def send(self, seconds, rows, cancel=None):
        """rows: {action name: one row of positions for each time}. cancel: seconds until the first goal is canceled."""
        goals = {}
        for name, positions in rows.items():
            goal = goals[name] = FollowJointTrajectory.Goal()
            goal.trajectory.joint_names = self.joints[name]
            goal.trajectory.points = [
                JointTrajectoryPoint(positions=[float(x) for x in row], time_from_start=Duration(seconds=float(t)).to_msg())
                for t, row in zip(seconds, positions)]
        futures = [self.clients_by_name[name].send_goal_async(goal) for name, goal in goals.items()]
        handles = [self.wait(future) for future in futures]
        if cancel is not None:
            time.sleep(cancel)
            handles[0].cancel_goal_async()
        for name, handle in zip(goals, handles):
            answer = self.wait(handle.get_result_async())
            word = {4: "succeeded", 5: "canceled", 6: "aborted"}.get(answer.status, answer.status)
            print(f"{name}: {word} {answer.result.error_string}", flush=True)

    def to_start(self, rows):
        """A smooth move of four seconds from the present positions to the first row."""
        self.latest.clear()
        while not all(joint in self.latest for name in rows for joint in self.joints[name]):
            rclpy.spin_once(self)
        now = {name: np.array([self.latest[joint] for joint in self.joints[name]]) for name in rows}
        if max(np.abs(now[name] - rows[name][0]).max() for name in rows) < 1e-5:
            return
        x = np.linspace(0, 1, 41)
        shape = (x**3 * (10 - 15 * x + 6 * x * x))[:, None]
        self.send(x * 4, {name: now[name] + (rows[name][0] - now[name]) * shape for name in rows})
