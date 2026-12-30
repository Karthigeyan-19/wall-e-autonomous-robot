"""Known-position Gazebo litter collection demo (not AI/SLAM/Nav2)."""

import math
import re
import subprocess
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Int32, String
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from .mission_core import WORLD, TARGETS, heading_and_distance, drive_command


class TrashMission(Node):
    def __init__(self):
        super().__init__('wall_e_trash_mission')
        self.publisher = self.create_publisher(TwistStamped, '/cmd_vel_raw', 10)
        self.count_pub = self.create_publisher(Int32, '/trash/collected_count', 10)
        self.remain_pub = self.create_publisher(Int32, '/trash/remaining', 10)
        self.status_pub = self.create_publisher(String, '/trash/status', 10)
        self.target_pub = self.create_publisher(String, '/trash/simulated_target', 10)
        self.create_subscription(Odometry, '/diff_drive_controller/odom', self.on_odom, 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)

        self.index = 0
        self.pose = None
        self.last_odom = 0.0
        self.last_scan = 0.0
        self.front_clearance = float('inf')
        self.next_remove_attempt = 0.0
        self.was_ready = False
        self.prev_status = None
        self.timer = self.create_timer(0.1, self.tick)
        self.get_logger().info('Trash simulation starts when LiDAR and wheel odometry become available.')
        self.get_logger().info('Targets are known Gazebo positions (not learned camera detections).')

    def on_odom(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                         1 - 2 * (q.y ** 2 + q.z ** 2))
        self.pose = (p.x, p.y, yaw)
        self.last_odom = time.monotonic()

    def on_scan(self, msg):
        min_dist = float('inf')
        for i, d in enumerate(msg.ranges):
            angle = msg.angle_min + i * msg.angle_increment
            if abs(angle) > 0.50 or not math.isfinite(d):
                continue
            if msg.range_min <= d <= msg.range_max:
                min_dist = min(min_dist, d)
        self.front_clearance = min_dist
        self.last_scan = time.monotonic()

    def publish_motion(self, linear, angular):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.twist.linear.x = float(linear)
        msg.twist.angular.z = float(angular)
        self.publisher.publish(msg)

    def announce(self, message):
        if message != self.prev_status:
            self.get_logger().info(message)
            self.prev_status = message
        self.status_pub.publish(String(data=message))

    def remove_model(self, model_name):
        # Gazebo UserCommands plugin (already included in the new world).
        request = 'name: "{}" type: MODEL'.format(model_name)
        try:
            result = subprocess.run(
                [
                    'gz', 'service', '-s', '/world/{}/remove'.format(WORLD),
                    '--reqtype', 'gz.msgs.Entity',
                    '--reptype', 'gz.msgs.Boolean',
                    '--timeout', '2500', '--req', request,
                ],
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
                timeout=5,
                check=False,
            )
        except (OSError, subprocess.TimeoutExpired) as exc:
            self.get_logger().error('Gazebo remove service could not be called: {}'.format(exc))
            return False
        # Do not credit a pickup unless Gazebo explicitly acknowledges it.
        if result.returncode == 0 and re.search(r'\bdata\s*:\s*true\b', result.stdout, re.I):
            return True
        self.get_logger().warning('Gazebo did not confirm removal of {}: {}'.format(
            model_name, (result.stdout + ' ' + result.stderr).strip()[:350]))
        return False

    def tick(self):
        now = time.monotonic()
        self.count_pub.publish(Int32(data=self.index))
        self.remain_pub.publish(Int32(data=len(TARGETS) - self.index))
        if self.index == len(TARGETS):
            self.publish_motion(0., 0.)
            self.announce('COMPLETE: all {} simulated trash objects collected'.format(len(TARGETS)))
            return

        if (self.pose is None or now - self.last_odom > 2.0
                or now - self.last_scan > 2.0):
            self.publish_motion(0., 0.)
            self.announce('WAITING: /diff_drive_controller/odom and /scan must both be live')
            return

        if not self.was_ready:
            self.was_ready = True
            self.get_logger().info('Odometry and LiDAR active; beginning collection route.')

        name, label, goal_x, goal_y = TARGETS[self.index]
        error, distance = heading_and_distance(*self.pose, goal_x, goal_y)
        self.target_pub.publish(String(data='{} ({:.2f}, {:.2f}) range {:.2f} m'.format(
            label, goal_x, goal_y, distance)))

        linear, angular, reached = drive_command(error, distance)
        if reached:
            self.publish_motion(0., 0.)
            if now >= self.next_remove_attempt:
                self.announce('COLLECTING: {} (Gazebo model {})'.format(label, name))
                if self.remove_model(name):
                    self.index += 1
                    self.get_logger().info('Collected {}. Total {}/{}'.format(label, self.index, len(TARGETS)))
                    self.next_remove_attempt = 0.0
                else:
                    self.next_remove_attempt = now + 3.0
            return

        if linear > 0. and self.front_clearance < 0.70:
            self.publish_motion(0., 0.)
            self.announce('BLOCKED: obstacle < 0.70 m; no unsafe automatic bypass')
            return

        self.publish_motion(linear, angular)
        self.announce('NAVIGATING: {} ({}/{})'.format(label, self.index + 1, len(TARGETS)))


def main(args=None):
    rclpy.init(args=args)
    node = TrashMission()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish_motion(0., 0.)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
