"""Read-only Gazebo camera perception for colored simulation litter.

Does not drive WALL-E or alter the successful Nav2 mission.
"""
import json
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

from .vision_core import annotate, decode_bgr, detect_colors


class ColorVisionNode(Node):
    def __init__(self):
        super().__init__('wall_e_vision_observer')
        self.declare_parameter('min_area_px', 65)
        self.declare_parameter('max_update_hz', 3.0)
        self.min_area = int(self.get_parameter('min_area_px').value)
        self.max_update_hz = float(self.get_parameter('max_update_hz').value)
        self.last_processed = 0.0
        self.fx = None
        self.detection_pub = self.create_publisher(String, '/trash/vision/detections', 10)
        self.debug_pub = self.create_publisher(Image, '/trash/vision/debug_image', 10)
        self.create_subscription(Image, '/camera/image_raw', self.on_image, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, '/camera/camera_info', self.on_camera_info,
                                 qos_profile_sensor_data)
        self.get_logger().info('V5 color-observation mode: read-only, no AI model, no target depth.')

    def on_camera_info(self, msg):
        if len(msg.k) >= 1 and msg.k[0] > 0:
            self.fx = float(msg.k[0])

    def on_image(self, msg):
        now = time.monotonic()
        if self.max_update_hz > 0 and now - self.last_processed < 1.0 / self.max_update_hz:
            return
        self.last_processed = now
        try:
            bgr = decode_bgr(msg.data, msg.width, msg.height, msg.step, msg.encoding)
            detections = detect_colors(bgr, self.min_area, self.fx)
        except (ValueError, TypeError) as exc:
            self.get_logger().warn(f'Skipping camera frame: {exc}', throttle_duration_sec=5.0)
            return

        message = {
            'source': 'color_segmentation',
            'frame_id': msg.header.frame_id,
            'image_stamp': {'sec': msg.header.stamp.sec, 'nanosec': msg.header.stamp.nanosec},
            'image_size': [msg.width, msg.height],
            'has_metric_depth': False,
            'detections': detections,
        }
        self.detection_pub.publish(String(data=json.dumps(message, separators=(',', ':'))))
        annotated = annotate(bgr, detections)
        out = Image()
        out.header = msg.header
        out.height = msg.height
        out.width = msg.width
        out.encoding = 'bgr8'
        out.is_bigendian = 0
        out.step = msg.width * 3
        out.data = annotated.tobytes()
        self.debug_pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = ColorVisionNode()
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
