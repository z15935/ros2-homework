import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

rclpy.init()
node = rclpy.create_node('factory_align')
heading = None


def read_pose(message):
    global heading
    q = message.pose.pose.orientation
    heading = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y*q.y + q.z*q.z))


node.create_subscription(Odometry, '/odom', read_pose, 10)
publisher = node.create_publisher(Twist, '/cmd_vel', 10)
try:
    deadline = time.monotonic() + 40
    while time.monotonic() < deadline:
        heading = None
        rclpy.spin_once(node, timeout_sec=0.15)
        if heading is None:
            continue
        if abs(heading) < 0.12:
            print('Aligned odometry yaw', heading, flush=True)
            break
        command = Twist()
        command.angular.z = math.copysign(min(0.65, max(0.22, abs(heading))), -heading)
        publisher.publish(command)
        time.sleep(0.07)
    else:
        raise RuntimeError('Alignment timed out')
finally:
    for _ in range(5):
        publisher.publish(Twist())
        time.sleep(0.1)
    node.destroy_node()
    rclpy.shutdown()
