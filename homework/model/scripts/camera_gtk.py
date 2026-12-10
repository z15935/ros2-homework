from pathlib import Path
import os
import time

import cv2
import gi
gi.require_version('Gtk', '3.0')
gi.require_version('GdkPixbuf', '2.0')
from gi.repository import GdkPixbuf, GLib, Gtk
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from cv_bridge import CvBridge

rclpy.init()
node = rclpy.create_node('wpb_live_gtk')
bridge = CvBridge()
window = Gtk.Window(title='WPB Kinect — 实时相机')
window.set_default_size(800, 480)
preview = Gtk.Image()
status = Gtk.Label(label='等待 Kinect 图像')
panel = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=5)
panel.pack_start(preview, True, True, 0)
panel.pack_start(status, False, False, 8)
window.add(panel)
window.connect('destroy', Gtk.main_quit)
window.show_all()
window.present()
count = 0
last_frame = 0
first_frame = 0


def receive(message):
    global count, last_frame, first_frame
    rgb = bridge.imgmsg_to_cv2(message, 'rgb8')
    count += 1
    last_frame = time.monotonic()
    if count == 1:
        first_frame = last_frame
    fps = (count - 1) / max(.001, last_frame - first_frame)
    image = cv2.resize(rgb, (800, 450))
    preview.set_from_pixbuf(GdkPixbuf.Pixbuf.new_from_bytes(
        GLib.Bytes.new(image.tobytes()), GdkPixbuf.Colorspace.RGB, False, 8, 800, 450, 2400
    ))
    status.set_text(f'实时  ·  {rgb.shape[1]} × {rgb.shape[0]}  ·  第 {count} 帧  ·  {fps:.1f} FPS')
    if count in (1, 10, 20) or count % 50 == 0:
        print(f'FRAME {count} stamp={message.header.stamp.sec}.{message.header.stamp.nanosec:09d} fps={fps:.2f}', flush=True)
        if count <= 20:
            directory = Path(os.environ.get('WPB_CAMERA_EVIDENCE_DIR', str(Path.home() / 'Desktop/model/results')))
            path = directory / f'wpb-camera-frame-{count}.png'
            cv2.imwrite(str(path), cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))


def tick():
    if not rclpy.ok():
        Gtk.main_quit()
        return False
    rclpy.spin_once(node, timeout_sec=0)
    if count and time.monotonic() - last_frame > 5:
        status.set_text(f'等待新帧  ·  最近收到第 {count} 帧')
    return True


node.create_subscription(Image, '/kinect2/qhd/image_raw', receive,
                         QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
GLib.timeout_add(20, tick)
try:
    Gtk.main()
finally:
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
