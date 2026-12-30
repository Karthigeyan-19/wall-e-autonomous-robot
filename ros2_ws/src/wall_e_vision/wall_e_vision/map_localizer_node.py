"""V6 passive camera-to-map projection. Publishes estimates; never drives robot.

Uses the camera's *image capture timestamp* (not latest TF) to transform the
bottom center of each color-segmentation blob onto a known flat floor.
"""
import json
import math
import time

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo
from std_msgs.msg import String
from geometry_msgs.msg import PoseArray, Pose
from tf2_ros import Buffer, TransformListener, TransformException
from visualization_msgs.msg import Marker, MarkerArray

from .ground_projection import bbox_contact_pixel, ground_point

COLOR_RGB = {
    'red': (0.9, 0.12, 0.09), 'orange': (0.9, 0.42, 0.07),
    'yellow': (0.98, 0.82, 0.07), 'green': (0.1, 0.8, 0.15),
    'cyan': (0.08, 0.75, 0.85), 'blue': (0.1, 0.3, 0.95),
}


class MapLocalizer(Node):
    def __init__(self):
        super().__init__('wall_e_vision_map_localizer')
        self.declare_parameter('camera_optical_frame', 'camera_optical_frame')
        self.declare_parameter('ground_z', 0.0)
        self.declare_parameter('max_range_m', 5.5)
        self.declare_parameter('max_x_abs', 4.1)
        self.declare_parameter('max_y_abs', 3.1)
        self.camera_frame = str(self.get_parameter('camera_optical_frame').value)
        self.ground_z = float(self.get_parameter('ground_z').value)
        self.max_range = float(self.get_parameter('max_range_m').value)
        self.max_x = float(self.get_parameter('max_x_abs').value)
        self.max_y = float(self.get_parameter('max_y_abs').value)
        self.intrinsics = None
        self.pending = []
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.map_pub = self.create_publisher(String, '/trash/vision/map_targets', 10)
        self.pose_pub = self.create_publisher(PoseArray, '/trash/vision/map_target_poses', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/trash/vision/markers', 10)
        self.create_subscription(CameraInfo, '/camera/camera_info', self.on_info,
                                 qos_profile_sensor_data)
        self.create_subscription(String, '/trash/vision/detections', self.on_detection, 10)
        self.create_timer(0.08, self.process_pending)
        self.get_logger().info('V6 READ-ONLY camera-to-ground map projection enabled. '
                               'V4 Nav2 collection remains in control.')

    def on_info(self, msg):
        if len(msg.k) != 9 or msg.k[0] <= 0 or msg.k[4] <= 0:
            return
        # The V5 Gazebo camera sim has no distortion; no image rectification is applied.
        if msg.d and any(abs(v) > 1e-5 for v in msg.d):
            self.get_logger().warn('Nonzero camera distortion: rectified input required',
                                   throttle_duration_sec=10.0)
            self.intrinsics = None
            return
        self.intrinsics = (float(msg.k[0]), float(msg.k[4]),
                           float(msg.k[2]), float(msg.k[5]))

    def on_detection(self, msg):
        try:
            payload = json.loads(msg.data)
            stamp = payload.get('image_stamp')
            if not isinstance(stamp, dict) or not all(k in stamp for k in ('sec', 'nanosec')):
                self.get_logger().warn('V5 detector missing image_stamp; rebuild wall_e_vision.',
                                       throttle_duration_sec=10.0)
                return
            # Don't accept unbounded or malformed data from a JSON topic.
            sec, nsec = int(stamp['sec']), int(stamp['nanosec'])
            if sec < 0 or not 0 <= nsec < 1000000000:
                return
            detections = payload['detections']
            if not isinstance(detections, list):
                return
        except (ValueError, TypeError, KeyError, OverflowError):
            return
        # Keep recent samples only. Try again briefly if TF hasn't arrived yet.
        self.pending.append((time.monotonic(), sec, nsec, detections[:20]))
        self.pending = self.pending[-5:]

    def process_pending(self):
        if self.intrinsics is None or not self.pending:
            return
        for item in list(self.pending):
            received, sec, nsec, detections = item
            if time.monotonic() - received > 0.8:
                self.pending.remove(item)
                continue
            capture_time = Time(seconds=sec, nanoseconds=nsec)
            if not self.buffer.can_transform('map', self.camera_frame, capture_time,
                                             timeout=Duration(seconds=0.0)):
                continue
            try:
                transform = self.buffer.lookup_transform('map', self.camera_frame, capture_time)
            except TransformException:
                continue
            self.pending.remove(item)
            self.publish_projection(transform, detections, sec, nsec)

    def publish_projection(self, transform, detections, sec, nsec):
        t, q = transform.transform.translation, transform.transform.rotation
        origin = (t.x, t.y, t.z)
        quaternion = (q.x, q.y, q.z, q.w)
        fx, fy, cx, cy = self.intrinsics
        found = []
        for detection in detections:
            try:
                color = detection['color']
                if color not in COLOR_RGB:
                    continue
                u, v = bbox_contact_pixel(detection['bbox_xywh'])
                estimate = ground_point(u, v, fx, fy, cx, cy, origin, quaternion,
                                        floor_z=self.ground_z, max_range=self.max_range)
                if estimate is None:
                    continue
                x, y, range_m = estimate
                if abs(x) > self.max_x or abs(y) > self.max_y:
                    continue
                found.append({'color': color, 'map_xy': [round(x, 3), round(y, 3)],
                              'range_m': round(range_m, 3), 'bbox_xywh': detection['bbox_xywh'],
                              'approximate': True, 'method': 'ground_plane_ray_intersection'})
            except (ValueError, TypeError, KeyError):
                continue
        output = {'frame_id': 'map', 'camera_frame': self.camera_frame,
                  'image_stamp': {'sec': sec, 'nanosec': nsec},
                  'assumptions': ['flat_ground', 'rectified_pinhole_camera',
                                  'blob_bottom_pixel_is_ground_contact'],
                  'drive_enabled': False, 'targets': found}
        self.map_pub.publish(String(data=json.dumps(output, separators=(',', ':'))))
        pose_array = PoseArray()
        pose_array.header.frame_id = 'map'
        pose_array.header.stamp.sec, pose_array.header.stamp.nanosec = sec, nsec
        marker_array = MarkerArray()
        clear = Marker()
        clear.header.frame_id = 'map'
        clear.action = Marker.DELETEALL
        marker_array.markers.append(clear)
        for i, target in enumerate(found):
            x, y = target['map_xy']
            pose = Pose()
            pose.position.x, pose.position.y = x, y
            pose.orientation.w = 1.0
            pose_array.poses.append(pose)
            marker = Marker()
            marker.header.frame_id = 'map'
            marker.header.stamp.sec, marker.header.stamp.nanosec = sec, nsec
            marker.ns = 'wall_e_camera_estimates'
            marker.id = i
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD
            marker.pose = pose
            marker.pose.position.z = 0.08
            marker.scale.x = marker.scale.y = marker.scale.z = 0.16
            r, g, b = COLOR_RGB[target['color']]
            marker.color.r, marker.color.g, marker.color.b, marker.color.a = r, g, b, 0.95
            marker_array.markers.append(marker)
        self.pose_pub.publish(pose_array)
        self.marker_pub.publish(marker_array)


def main(args=None):
    rclpy.init(args=args)
    node = MapLocalizer()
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
