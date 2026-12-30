"""Optional lightweight RGB color observations from actual Gazebo camera frames.

This node DOES NOT select mission waypoints and DOES NOT use a trained AI model.
"""
import json
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String


def color_counts(msg):
    encoding = msg.encoding.lower()
    if encoding not in ('rgb8', 'bgr8', 'rgba8', 'bgra8'):
        return None
    channels = 4 if 'a8' in encoding else 3
    if msg.step < msg.width * channels:
        return None
    arr = np.frombuffer(msg.data, dtype=np.uint8)
    if arr.size < msg.height * msg.step:
        return None
    pixels = arr[:msg.height * msg.step].reshape(msg.height, msg.step)
    pixels = pixels[:, :msg.width * channels].reshape(msg.height, msg.width, channels)[::4, ::4]
    if encoding.startswith('bgr'):
        b, g, r = (pixels[..., i].astype(np.uint16) for i in range(3))
    else:
        r, g, b = (pixels[..., i].astype(np.uint16) for i in range(3))
    masks = {
        'red': (r > 145) & (r > 1.55*g) & (r > 1.45*b),
        'green': (g > 110) & (g > 1.40*r) & (g > 1.20*b),
        'blue': (b > 130) & (b > 1.30*r) & (b > 1.18*g),
        'yellow': (r > 140) & (g > 120) & (b < 110),
        'cyan': (b > 115) & (g > 115) & (r < 105),
        'orange': (r > 150) & (65 < g) & (g < 160) & (b < 95),
    }
    return {name: int(mask.sum()) for name, mask in masks.items() if int(mask.sum()) >= 10}


class CameraColorDetector(Node):
    def __init__(self):
        super().__init__('wall_e_camera_color_detector')
        self.create_subscription(Image, '/camera/image_raw', self.detect, qos_profile_sensor_data)
        self.output = self.create_publisher(String, '/trash/camera_colors', 10)
        self.last_update = 0.0
        self.get_logger().info('Camera color observations active (not a trained ML detector).')

    def detect(self, msg):
        now = time.monotonic()
        if now - self.last_update < 1.0:
            return
        counts = color_counts(msg)
        if counts is None:
            return
        self.last_update = now
        self.output.publish(String(data=json.dumps(counts, sort_keys=True)))


def main(args=None):
    rclpy.init(args=args)
    node = CameraColorDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
