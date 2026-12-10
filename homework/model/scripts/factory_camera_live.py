import sys
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


def main():
    print('Starting WPB camera window', flush=True)
    rclpy.init()
    print('ROS initialized', flush=True)
    node = rclpy.create_node('factory_camera_live')
    print('ROS node created', flush=True)
    bridge = CvBridge()
    window = 'WPB Kinect - Live RGB'
    topic = sys.argv[1] if len(sys.argv) > 1 else '/kinect2/qhd/image_raw'
    frame = None
    count = 0
    reported = 0
    updated = 0.0

    def on_frame(message):
        nonlocal frame, count, updated
        frame = bridge.imgmsg_to_cv2(message, 'bgr8')
        count += 1
        updated = time.monotonic()
        if count == 1 or count % 20 == 0:
            print(f'{topic}: {frame.shape[1]}x{frame.shape[0]}, frames={count}', flush=True)

    node.create_subscription(Image, topic, on_frame, qos_profile_sensor_data)
    cv2.namedWindow(window, cv2.WINDOW_NORMAL)
    waiting = np.zeros((480, 860, 3), dtype=np.uint8)
    cv2.putText(waiting, f'Waiting for {topic}', (22, 244),
                cv2.FONT_HERSHEY_SIMPLEX, .75, (230, 230, 230), 2)
    cv2.imshow(window, waiting)
    print('Window initialized', flush=True)
    cv2.resizeWindow(window, 860, 520)
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.08)
            if count != reported:
                preview = frame.copy()
                cv2.putText(preview, f'LIVE  |  frame {count}', (18, 36),
                            cv2.FONT_HERSHEY_SIMPLEX, .8, (60, 255, 90), 2)
                cv2.imshow(window, preview)
                reported = count
            elif time.monotonic() - updated > 3:
                cv2.imshow(window, waiting)
            if cv2.waitKey(1) & 255 in (27, ord('q')):
                break
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
