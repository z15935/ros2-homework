import math
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry, Path
from rclpy.action import ActionClient
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener
from rclpy.time import Time


def main():
    rclpy.init()
    node = Node('factory_route_validation')
    tf = Buffer()
    listener = TransformListener(tf, node)
    odom = None
    cmd = None
    plan = None
    def read_odom(msg):
        nonlocal odom
        p = msg.pose.pose.position
        odom = (round(p.x, 3), round(p.y, 3))
    def read_cmd(msg):
        nonlocal cmd
        cmd = (round(msg.linear.x, 3), round(msg.angular.z, 3))
    def read_plan(msg):
        nonlocal plan
        plan = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
    node.create_subscription(Odometry, '/odom', read_odom, 10)
    node.create_subscription(Twist, '/cmd_vel', read_cmd, 10)
    node.create_subscription(Path, '/plan', read_plan, 10)
    client = ActionClient(node, NavigateToPose, '/navigate_to_pose')
    try:
        if not client.wait_for_server(timeout_sec=20):
            raise RuntimeError('NavigateToPose unavailable')
        arguments = sys.argv[1:]
        if not arguments or len(arguments) % 3:
            raise ValueError('Supply x y yaw for each goal')
        for index in range(0, len(arguments), 3):
            x, y, yaw = map(float, arguments[index:index + 3])
            started = time.monotonic()
            next_log = started
            plan = None
            feedback = None
            def capture_feedback(msg):
                nonlocal feedback
                feedback = msg.feedback.distance_remaining
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = 'map'
            goal.pose.pose.position.x = x
            goal.pose.pose.position.y = y
            goal.pose.pose.orientation.z = math.sin(yaw / 2)
            goal.pose.pose.orientation.w = math.cos(yaw / 2)
            pending = client.send_goal_async(goal, feedback_callback=capture_feedback)
            rclpy.spin_until_future_complete(node, pending, timeout_sec=15)
            if not pending.done() or not pending.result().accepted:
                raise RuntimeError('Goal not accepted')
            handle = pending.result()
            result = handle.get_result_async()
            print('GOAL', x, y, flush=True)
            while not result.done() and time.monotonic() - started < 195:
                rclpy.spin_once(node, timeout_sec=0.2)
                if time.monotonic() >= next_log:
                    print('ODOM', odom, 'CMD', cmd, 'REMAINING', feedback, flush=True)
                    if plan:
                        samples = plan[::max(1, len(plan)//12)] + [plan[-1]]
                        print('PLAN', [(round(a, 2), round(b, 2)) for a, b in samples], flush=True)
                    next_log += 8
            if not result.done():
                rclpy.spin_until_future_complete(node, handle.cancel_goal_async(), timeout_sec=10)
                raise RuntimeError('Goal timed out')
            end = tf.lookup_transform('map', 'base_footprint', Time()).transform.translation
            distance = math.hypot(end.x-x, end.y-y)
            print('FINAL', round(end.x,3), round(end.y,3), 'ERROR_M', round(distance,3),
                  'STATUS', result.result().status, flush=True)
            if result.result().status != 4:
                raise RuntimeError('Navigation did not succeed')
    finally:
        listener.unregister()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
