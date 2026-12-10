import math
import time

import rclpy
from gazebo_msgs.srv import GetEntityState
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from std_srvs.srv import SetBool


def main():
    rclpy.init()
    node = rclpy.create_node('factory_pick_verify')
    location = None

    def odom(message):
        nonlocal location
        p = message.pose.pose.position
        location = (p.x, p.y)

    node.create_subscription(Odometry, '/odom', odom, 10)
    speed = node.create_publisher(Twist, '/cmd_vel', 10)
    arm = node.create_publisher(JointState, '/wpb_home/mani_ctrl', 10)
    state = node.create_client(GetEntityState, '/gazebo/get_entity_state')
    suction = node.create_client(SetBool, '/factory/suction')

    def switch(enabled):
        request = SetBool.Request()
        request.data = enabled
        future = suction.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=10)
        if not future.done() or not future.result().success:
            raise RuntimeError('Suction service not confirmed')
        print('SUCTION', enabled, flush=True)

    def position():
        request = GetEntityState.Request()
        request.name = 'factory_sample'
        request.reference_frame = 'world'
        future = state.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=10)
        if not future.done() or not future.result().success:
            raise RuntimeError('Gazebo box position unavailable')
        p = future.result().state.pose.position
        return (p.x, p.y, p.z)

    def command_arm(height, opening, seconds):
        message = JointState()
        message.name = ['lift', 'gripper']
        message.position = [height, opening]
        until = time.monotonic() + seconds
        while time.monotonic() < until:
            arm.publish(message)
            rclpy.spin_once(node, timeout_sec=.1)
            time.sleep(.13)

    def move(x, y):
        until = time.monotonic() + 60
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=.1)
            if location is None:
                continue
            dx, dy = x-location[0], y-location[1]
            if math.hypot(dx, dy) < .025:
                speed.publish(Twist())
                return
            command = Twist()
            command.linear.x = max(-.16, min(.16, dx*1.5))
            command.linear.y = max(-.16, min(.16, dy*1.5))
            speed.publish(command)
            time.sleep(.06)
        raise RuntimeError(f'Base did not reach {(x, y)}, current {location}')

    try:
        if not state.wait_for_service(timeout_sec=20):
            raise RuntimeError('Gazebo entity-state service unavailable')
        if not suction.wait_for_service(timeout_sec=20):
            raise RuntimeError('Suction service unavailable')
        initial = position()
        print('INITIAL_BOX', initial, flush=True)
        command_arm(initial[2], .15, 8)
        switch(True)
        move(initial[0]-.68, initial[1])
        command_arm(initial[2], .15, 4)
        command_arm(initial[2]+.095, .15, 8)
        lifted = position()
        print('LIFTED_BOX', lifted, flush=True)
        if lifted[2]-initial[2] < .045:
            raise RuntimeError('Box did not lift')
        move(initial[0]-1.10, initial[1])
        move(initial[0]-1.10, initial[1]-1)
        carrying = position()
        print('CARRIED_BOX', carrying, flush=True)
        if carrying[2] < initial[2]+.035 or carrying[1] > initial[1]-.8:
            raise RuntimeError('Box did not follow the robot')
        switch(False)
        command_arm(initial[2]+.095, .15, 10)
        delivered = position()
        print('RELEASED_BOX', delivered, flush=True)
        if abs(delivered[1]-(initial[1]-1)) > .18 or delivered[2] > .16:
            raise RuntimeError('Box did not settle in delivery zone')
        print('PICK_CARRY_RELEASE_VERIFIED', flush=True)
    finally:
        for _ in range(5):
            speed.publish(Twist())
            time.sleep(.05)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
