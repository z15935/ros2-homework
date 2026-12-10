import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node


def main():
    rclpy.init()
    node = Node('factory_mapping_driver')
    pose = None
    received = 0.0

    def update(message):
        nonlocal pose, received
        p, q = message.pose.pose.position, message.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
        pose = (p.x, p.y, yaw)
        received = time.monotonic()

    subscription = node.create_subscription(Odometry, '/odom', update, 10)
    publisher = node.create_publisher(Twist, '/cmd_vel', 10)
    try:
        until = time.monotonic() + 40
        while pose is None or not publisher.get_subscription_count():
            if time.monotonic() > until:
                raise RuntimeError('Missing odometry or velocity subscriber')
            rclpy.spin_once(node, timeout_sec=0.2)
        if math.hypot(pose[0] + 6, pose[1] + 0.5) > 0.3:
            raise RuntimeError(f'Expected the factory spawn at (-6, -0.5), got {pose}')
        print('Initial odometry', pose, flush=True)
        route = [
            (-8, -0.5), (-8, 5.3), (-2.5, 5.3), (-8, 5.3),
            (-8, -5.9), (-1.1, -5.9), (-1.1, -2.5), (-1.7, -0.4),
            (0, -0.1), (7.9, 0), (7.9, -5.9), (2.1, -5.9),
            (2.1, -1.9), (4.0, -0.2), (7.9, 0), (7.9, 5.5),
            (1.65, 5.5), (0.1, 2.4), (0, 0), (-6, -0.5),
        ]
        for tx, ty in route:
            until = time.monotonic() + 150
            while True:
                rclpy.spin_once(node, timeout_sec=0.08)
                now = time.monotonic()
                if now > until or now - received > 4:
                    raise RuntimeError(f'Waypoint {(tx, ty)} not reached: {pose}')
                x, y, yaw = pose
                distance = math.hypot(tx - x, ty - y)
                if distance < 0.18:
                    print('Reached', (tx, ty), pose, flush=True)
                    break
                error = math.atan2(ty-y, tx-x) - yaw
                error = math.atan2(math.sin(error), math.cos(error))
                cmd = Twist()
                cmd.angular.z = max(-0.75, min(0.75, error * 1.8))
                if abs(error) < 0.65:
                    cmd.linear.x = min(0.68, distance * 1.3)
                publisher.publish(cmd)
                time.sleep(0.045)
    finally:
        for _ in range(5):
            publisher.publish(Twist())
            time.sleep(0.1)
        node.destroy_subscription(subscription)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
