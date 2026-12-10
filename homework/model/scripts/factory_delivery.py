#!/usr/bin/env python3
"""One factory delivery. RGB-D determines the pickup; Gazebo poses measure the result."""
import argparse
import json
import math
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from cv_bridge import CvBridge
from gazebo_msgs.srv import GetEntityState
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_srvs.srv import SetBool
from tf2_ros import Buffer, TransformException, TransformListener


def seconds(header):
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def transform_point(transform, point):
    q = transform.rotation
    vector = np.array([q.x, q.y, q.z])
    offset = transform.translation
    return point + 2 * np.cross(vector, np.cross(vector, point) + q.w * point) + [
        offset.x, offset.y, offset.z
    ]


class Mission(Node):
    def __init__(self, evidence):
        super().__init__('factory_delivery', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.evidence = evidence
        self.started = time.monotonic()
        self.bridge = CvBridge()
        self.rgb = self.depth = self.info = None
        self.new_rgb = 0.0
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.nav = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.initial = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.velocity = self.create_publisher(Twist, '/cmd_vel', 10)
        self.arm = self.create_publisher(JointState, '/wpb_home/mani_ctrl', 10)
        self.suction = self.create_client(SetBool, '/factory/suction')
        self.state = self.create_client(GetEntityState, '/gazebo/get_entity_state')
        self.active_goal = None
        self.pending_goal = None
        for kind, suffix, attr in [(Image, 'image_raw', 'rgb'), (Image, 'depth/image_raw', 'depth'),
                                   (CameraInfo, 'camera_info', 'info')]:
            self.create_subscription(kind, '/kinect2/sd/' + suffix,
                                     lambda message, key=attr: setattr(self, key, message),
                                     qos_profile_sensor_data)

    def log(self, event, **values):
        data = dict(event=event, elapsed_s=round(time.monotonic() - self.started, 2), **values)
        print(json.dumps(data, ensure_ascii=False), flush=True)

    def until(self, predicate, timeout, error):
        end = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < end:
            result = predicate()
            if result is not None:
                return result
            rclpy.spin_once(self, timeout_sec=.1)
        raise RuntimeError(error)

    def wait_future(self, future, timeout, error):
        self.until(lambda: True if future.done() else None, timeout, error)
        return future.result()

    def lookup(self, parent, child, stamp=None):
        try:
            return self.buffer.lookup_transform(parent, child, stamp or Time()).transform
        except TransformException:
            return None

    def initialize(self, pose):
        self.until(lambda: True if self.initial.get_subscription_count() else None, 70, 'AMCL unavailable')
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        x, y, yaw = pose
        position = msg.pose.pose.position
        position.x, position.y = x, y
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        for index in [0, 7, 35]:
            msg.pose.covariance[index] = .04
        for _ in range(5):
            msg.header.stamp = self.get_clock().now().to_msg()
            self.initial.publish(msg)
            self.spin_for(.65)
        self.until(lambda: self.lookup('map', 'base_footprint'), 25, 'AMCL did not publish map TF')

    def spin_for(self, duration):
        end = time.monotonic() + duration
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=.075)

    def goto(self, name, pose):
        if not self.nav.wait_for_server(timeout_sec=25):
            raise RuntimeError('NavigateToPose unavailable')
        x, y, yaw = pose
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.log('NAV_START', stage=name, target=list(pose))
        self.pending_goal = self.nav.send_goal_async(goal)
        self.active_goal = self.wait_future(self.pending_goal, 25, f'{name}: goal request timed out')
        self.pending_goal = None
        if not self.active_goal.accepted:
            self.active_goal = None
            raise RuntimeError(f'{name}: goal rejected')
        result = self.wait_future(self.active_goal.get_result_async(), 240, f'{name}: navigation timed out')
        self.active_goal = None
        tf = self.lookup('map', 'base_footprint')
        error = math.hypot(tf.translation.x - x, tf.translation.y - y) if tf else None
        self.log('NAV_RESULT', stage=name, status=result.status, error_m=error)
        if result.status != GoalStatus.STATUS_SUCCEEDED or error is None or error > .30:
            raise RuntimeError(f'{name}: navigation did not reach target')

    def detection(self):
        if self.rgb is None or self.depth is None or self.info is None:
            return None
        stamp = seconds(self.rgb.header)
        if stamp <= self.new_rgb or abs(stamp - seconds(self.depth.header)) > .125:
            return None
        self.new_rgb = stamp
        image = self.bridge.imgmsg_to_cv2(self.rgb, 'bgr8')
        depth = self.bridge.imgmsg_to_cv2(self.depth)
        if image.shape[:2] != depth.shape or (self.info.height, self.info.width) != depth.shape:
            return None
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, (137, 135, 95), (174, 255, 255))
        n, _, stats, _ = cv2.connectedComponentsWithStats(mask)
        if n < 2:
            return None
        x, y, w, h, area = (int(i) for i in max(stats[1:], key=lambda i: i[4]))
        if area < 35 or not .3 < w / max(h, 1) < 2.5:
            return None
        u, v = x + w // 2, y + h // 2
        patch = depth[max(0,v-2):v+3, max(0,u-2):u+3]
        good = patch[np.isfinite(patch) & (patch > 0)]
        if len(good) < 5:
            return None
        z = float(np.median(good)) / (1000 if depth.dtype == np.uint16 else 1)
        fx, _, cx, _, fy, cy, *_ = self.info.k
        if min(fx, fy) <= 0 or not .5 < z < 2.8:
            return None
        optical = [(u-cx)*z/fx, (v-cy)*z/fy, z]
        tf = self.lookup('odom', self.depth.header.frame_id, Time.from_msg(self.depth.header.stamp))
        if tf is None:
            return None
        point = transform_point(tf, np.array(optical))
        cv2.rectangle(image, (x,y), (x+w,y+h), (80,255,80), 2)
        cv2.putText(image, f'BOX-P01 {z:.2f} m', (max(0,x-55),max(18,y-8)),
                    cv2.FONT_HERSHEY_SIMPLEX,.55,(80,255,80),2)
        return point, image

    def locate(self):
        self.new_rgb = self.get_clock().now().nanoseconds / 1e9
        measurements = []
        image = None
        end = time.monotonic() + 45
        while time.monotonic() < end and len(measurements) < 5:
            rclpy.spin_once(self, timeout_sec=.1)
            sample = self.detection()
            if sample is not None:
                point, image = sample
                measurements.append(point)
        if len(measurements) < 5:
            raise RuntimeError(f'only {len(measurements)} valid observations of BOX-P01')
        target = np.median(measurements, axis=0)
        if np.max(np.linalg.norm(np.asarray(measurements) - target, axis=1)) > .16:
            raise RuntimeError('RGB-D positions were inconsistent')
        cv2.imwrite(str(self.evidence / 'box-p01.png'), image)
        base = self.lookup('odom', 'base_footprint')
        if base is None or not .40 < target[2] < .72:
            raise RuntimeError(f'RGB-D estimated unsupported box height: {target[2]:.3f}')
        distance = math.hypot(*(target[:2] - [base.translation.x, base.translation.y]))
        if not .78 < distance < 2.3:
            raise RuntimeError(f'box outside local approach range: {distance:.3f}')
        self.log('VISION_LOCALIZED', samples=len(measurements), label_odom=target.tolist(),
                 distance_m=distance)
        return target

    def move_to_box(self, target, standoff):
        deadline = time.monotonic() + 45
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=.09)
            tf = self.lookup('odom', 'base_footprint')
            if tf is None:
                self.velocity.publish(Twist())
                continue
            q = tf.rotation
            yaw = math.atan2(2*(q.w*q.z + q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
            dx, dy = target[:2] - [tf.translation.x, tf.translation.y]
            forward = math.cos(yaw)*dx + math.sin(yaw)*dy
            lateral = -math.sin(yaw)*dx + math.cos(yaw)*dy
            if abs(forward-standoff) < .025 and abs(lateral) < .030:
                self.stop()
                self.log('APPROACH_ALIGNED', forward_m=float(forward), lateral_m=float(lateral))
                return
            cmd = Twist()
            cmd.linear.x = float(np.clip((forward-standoff)*1.4,-.12,.12))
            cmd.linear.y = float(np.clip(lateral*1.4,-.10,.10))
            self.velocity.publish(cmd)
        raise RuntimeError('vision approach timed out')

    def set_lift(self, target, duration):
        msg = JointState()
        msg.name, msg.position = ['lift', 'gripper'], [float(target), .15]
        end = time.monotonic() + duration
        while time.monotonic() < end:
            self.arm.publish(msg)
            self.spin_for(.2)

    def set_suction(self, enabled):
        result = self.wait_future(self.suction.call_async(SetBool.Request(data=enabled)), 12, 'suction service timeout')
        if not result.success:
            raise RuntimeError('suction command rejected')
        self.log('SUCTION', enabled=enabled)

    def box_position(self, stage):
        request = GetEntityState.Request(name='factory_sample', reference_frame='world')
        result = self.wait_future(self.state.call_async(request), 12, 'Gazebo evidence service timeout')
        if not result.success:
            raise RuntimeError('Gazebo did not return cargo pose')
        p = result.state.pose.position
        pose = [p.x, p.y, p.z]
        self.log('BOX_MEASUREMENT', stage=stage, xyz=pose)
        return pose

    def stop(self):
        for _ in range(4):
            self.velocity.publish(Twist())
            self.spin_for(.10)

    def run(self, args):
        for service in (self.state, self.suction):
            if not service.wait_for_service(timeout_sec=25):
                raise RuntimeError('Gazebo factory services unavailable')
        self.initialize(args.spawn)
        self.goto('pickup', args.pickup)
        target = self.locate()
        # The visible marker is 12 mm above the box center on the front face.
        z = min(.70, float(target[2] - .012))
        before = self.box_position('initial')
        self.set_lift(z, 6)
        self.set_suction(True)
        self.move_to_box(target, .61)
        self.spin_for(2)
        self.set_lift(min(.70, z + .105), 8)
        lifted = self.box_position('lifted')
        if lifted[2] - before[2] < .04:
            raise RuntimeError('box failed the lift verification')
        self.goto('loaded_delivery', args.delivery)
        carried = self.box_position('carried')
        if carried[2] < before[2] + .035 or math.dist(carried[:2], before[:2]) < 3:
            raise RuntimeError('box was not carried to the delivery station')
        self.set_suction(False)
        self.spin_for(8)
        delivered = self.box_position('released')
        error = math.dist(delivered[:2], args.drop_zone)
        passed = error <= .52 and delivered[2] < .16
        if self.rgb is not None:
            cv2.imwrite(str(self.evidence / 'delivery-camera.png'),
                        self.bridge.imgmsg_to_cv2(self.rgb, 'bgr8'))
        self.log('MISSION_RESULT', passed=passed, drop_error_m=error,
                 cargo_displacement_m=math.dist(before[:2], delivered[:2]))
        if not passed:
            raise RuntimeError('box settled outside the delivery zone')

    def cleanup(self):
        try:
            if self.pending_goal is not None:
                goal = self.wait_future(self.pending_goal, 10, 'Nav2 goal acceptance unconfirmed')
                if goal.accepted:
                    self.active_goal = goal
            if self.active_goal is not None:
                self.wait_future(self.active_goal.cancel_goal_async(), 10, 'Nav2 cancel unconfirmed')
                self.wait_future(self.active_goal.get_result_async(), 10, 'Nav2 terminal status unconfirmed')
        finally:
            self.stop()
        before = self.lookup('odom', 'base_footprint')
        self.spin_for(2)
        after = self.lookup('odom', 'base_footprint')
        drift = None
        if before is not None and after is not None:
            drift = math.hypot(after.translation.x - before.translation.x,
                               after.translation.y - before.translation.y)
        self.log('STOP_COMMAND_SENT', odom_drift_m=drift)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--evidence', type=Path, required=True)
    parser.add_argument('--spawn', type=float, nargs=3, default=(-6.,-.5,0.))
    parser.add_argument('--pickup', type=float, nargs=3, default=(-8.9,-3.,0.))
    parser.add_argument('--delivery', type=float, nargs=3, default=(3.,-2.1,0.))
    parser.add_argument('--drop-zone', type=float, nargs=2, default=(3.65,-2.1))
    args = parser.parse_args()
    args.evidence.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    mission = Mission(args.evidence)
    status = 0
    try:
        mission.run(args)
    except Exception as exc:
        mission.log('MISSION_FAILED', reason=str(exc))
        status = 1
    finally:
        try:
            mission.cleanup()
        except Exception as exc:
            mission.log('STOP_UNCONFIRMED', reason=str(exc))
            status = 1
        mission.listener.unregister()
        mission.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    raise SystemExit(status)


if __name__ == '__main__':
    main()
