"""The same request as "ros2 service call /wmx/axes/start_pos", sent from a program."""
import rclpy
from rclpy.node import Node
from wmx_r2_message.srv import StartAxesPose

rclpy.init()
node = Node('move_axis')
client = node.create_client(StartAxesPose, '/wmx/axes/start_pos')
client.wait_for_service()

request = StartAxesPose.Request(axis=[0], target=[1000.0], velocity=[1000.0], acc=[10000.0], dec=[10000.0])
answer = client.call_async(request)
rclpy.spin_until_future_complete(node, answer)
print(answer.result().success, answer.result().message)
