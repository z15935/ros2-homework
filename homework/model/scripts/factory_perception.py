import sys
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


def main():
    rclpy.init()
    node = rclpy.create_node('factory_box_vision')
    bridge = CvBridge()
    matches = 0
    depth = None
    frames = 0

    def on_depth(message):
        nonlocal depth
        depth = bridge.imgmsg_to_cv2(message)

    def on_color(message):
        nonlocal matches, frames
        frame = bridge.imgmsg_to_cv2(message, 'bgr8')
        frames += 1
        if frames == 1:
            cv2.imwrite(sys.argv[1] + '.raw.png', frame)
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, (137, 135, 95), (174, 255, 255))
        count, _, stats, _ = cv2.connectedComponentsWithStats(mask)
        if count < 2:
            matches = 0
            return
        x, y, width, height, area = max(stats[1:], key=lambda item: item[4])
        center = (x + width // 2, y + height // 2)
        if area < 60 or not 0.3 < width / max(height, 1) < 2.5 or depth is None:
            matches = 0
            return
        if frame.shape[:2] != depth.shape[:2]:
            return
        u, v = center
        values = depth[v-2:v+3, u-2:u+3]
        valid = values[np.isfinite(values) & (values > 0)]
        if not valid.size:
            return
        distance = float(np.median(valid)) / (1000 if depth.dtype == np.uint16 else 1)
        matches += 1
        if matches == 4:
            cv2.rectangle(frame, (x, y), (x+width, y+height), (80, 255, 70), 2)
            cv2.putText(frame, f'BOX-P01  Z={distance:.2f} m', (max(0, x-55), max(18, y-9)),
                        cv2.FONT_HERSHEY_SIMPLEX, .53, (80, 255, 70), 2)
            if not cv2.imwrite(sys.argv[1], frame):
                raise RuntimeError('Could not save camera frame')
            print(f'BOX-P01 at {center}, depth={distance:.3f} m, four consecutive frames', flush=True)

    node.create_subscription(Image, '/kinect2/sd/depth/image_raw', on_depth, qos_profile_sensor_data)
    node.create_subscription(Image, '/kinect2/sd/image_raw', on_color, qos_profile_sensor_data)
    try:
        until = time.monotonic() + 120
        while matches < 4 and time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=.3)
        if matches < 4:
            raise RuntimeError(f'BOX-P01 label not detected with valid depth, RGB frames={frames}, depth={depth is not None}')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
