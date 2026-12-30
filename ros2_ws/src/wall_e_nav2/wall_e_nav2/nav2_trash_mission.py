"""WALL-E trash mission driven by Nav2 NavigateToPose goals.

No direct steering, no model or sensor changes. Uses known litter world positions;
this is a navigation demo, not learned vision / object detection.
"""
import math
import re
import subprocess
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import TwistStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Int32, String
from tf2_ros import Buffer, TransformException, TransformListener

from wall_e_trash.mission_core import WORLD, TARGETS
from .approach import approach_goal, pickup_alignment


class Nav2TrashMission(Node):
    def __init__(self):
        super().__init__('wall_e_nav2_trash_mission')
        self.client = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.count_pub = self.create_publisher(Int32, '/trash/collected_count', 10)
        self.remaining_pub = self.create_publisher(Int32, '/trash/remaining', 10)
        self.status_pub = self.create_publisher(String, '/trash/status', 10)
        self.target_pub = self.create_publisher(String, '/trash/simulated_target', 10)
        self.emergency_stop_pub = self.create_publisher(TwistStamped, '/cmd_vel_raw', 10)

        self.index = 0
        self.active = False
        self.halted = False
        self.attempts = 0
        self.max_attempts = 3
        self.status = 'WAITING_NAV2: navigation server and map localization'
        self.last_log = None
        self.last_feedback_distance = None
        self.next_goal_time = time.monotonic()
        self.goal_handle = None
        self.timer = self.create_timer(0.5, self.tick)
        self.get_logger().info('Nav2 collection mode: no direct /cmd_vel steering.')
        self.get_logger().info('Targets are fixed Gazebo positions, not camera AI detections.')

    def announce(self, status):
        self.status = status
        if status != self.last_log:
            self.last_log = status
            self.get_logger().info(status)

    def robot_pose(self):
        try:
            transform = self.buffer.lookup_transform('map', 'base_link', Time())
        except TransformException:
            return None
        p = transform.transform.translation
        q = transform.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return (p.x, p.y, yaw)

    def tick(self):
        self.count_pub.publish(Int32(data=self.index))
        self.remaining_pub.publish(Int32(data=len(TARGETS) - self.index))
        self.status_pub.publish(String(data=self.status))
        if self.index >= len(TARGETS):
            self.announce('COMPLETE: all 6 simulated trash objects collected with Nav2')
            return
        if self.halted or self.active or time.monotonic() < self.next_goal_time:
            return
        pose = self.robot_pose()
        if pose is None:
            self.announce('WAITING_MAP: need map -> odom -> base_link TF (AMCL)')
            return
        if not self.client.server_is_ready():
            self.announce('WAITING_NAV2: /navigate_to_pose action server not active')
            return
        self.start_goal(pose)

    def start_goal(self, pose):
        name, label, tx, ty = TARGETS[self.index]
        x, y, yaw = approach_goal(*pose, tx, ty, standoff=0.55)
        self.target_pub.publish(String(data=(
            f'{label}: object ({tx:.2f}, {ty:.2f}), '
            f'Nav2 standoff goal ({x:.2f}, {y:.2f})')))
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)
        self.active = True
        self.attempts += 1
        self.announce(f'NAV2: {label} ({self.index + 1}/{len(TARGETS)}), attempt {self.attempts}')
        future = self.client.send_goal_async(goal, feedback_callback=self.on_feedback)
        future.add_done_callback(self.on_goal_response)

    def on_feedback(self, event):
        self.last_feedback_distance = event.feedback.distance_remaining

    def on_goal_response(self, future):
        try:
            self.goal_handle = future.result()
        except Exception as exc:  # e.g. navigation server shutting down
            self.retry_or_halt(f'Nav2 action failed: {exc}')
            return
        if not self.goal_handle.accepted:
            self.retry_or_halt('Nav2 rejected goal')
            return
        self.goal_handle.get_result_async().add_done_callback(self.on_result)

    def on_result(self, future):
        self.active = False
        try:
            result = future.result()
        except Exception as exc:
            self.retry_or_halt(f'Nav2 result exception: {exc}')
            return
        if result.status != GoalStatus.STATUS_SUCCEEDED:
            self.retry_or_halt(f'Nav2 navigation status {result.status}')
            return

        pose = self.robot_pose()
        if pose is None:
            self.retry_or_halt('No localized pose to validate pickup')
            return
        name, label, tx, ty = TARGETS[self.index]
        aligned, distance, heading_error = pickup_alignment(*pose, tx, ty)
        if not aligned:
            self.retry_or_halt(f'Pickup not aligned: {distance:.2f}m, '
                               f'yaw error {math.degrees(heading_error):.1f}deg')
            return
        self.announce(f'COLLECTING: {label} (range {distance:.2f}m)')
        if not self.remove_model(name):
            self.retry_or_halt(f'Gazebo did not confirm removal of {label}')
            return
        self.index += 1
        self.attempts = 0
        self.last_feedback_distance = None
        self.announce(f'COLLECTED: {label} ({self.index}/{len(TARGETS)})')
        self.next_goal_time = time.monotonic() + 1.0

    def retry_or_halt(self, reason):
        self.active = False
        self.get_logger().warning(reason)
        if self.attempts >= self.max_attempts:
            self.halted = True
            self.announce(f'HALTED: {reason}; manual inspection required')
        else:
            self.announce(f'RETRYING: {reason}')
            self.next_goal_time = time.monotonic() + 2.0

    def remove_model(self, name):
        request = f'name: "{name}" type: MODEL'
        try:
            result = subprocess.run(
                ['gz', 'service', '-s', f'/world/{WORLD}/remove',
                 '--reqtype', 'gz.msgs.Entity', '--reptype', 'gz.msgs.Boolean',
                 '--timeout', '2500', '--req', request],
                capture_output=True, text=True, timeout=5, check=False)
        except (OSError, subprocess.TimeoutExpired) as exc:
            self.get_logger().error(f'Gazebo remove command failed: {exc}')
            return False
        if result.returncode == 0 and re.search(r'\bdata\s*:\s*true\b', result.stdout, re.I):
            return True
        self.get_logger().warning(f'Gazebo did not confirm removal: '
                                  f'{(result.stdout + result.stderr).strip()[:300]}')
        return False

    def stop(self):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        self.emergency_stop_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = Nav2TrashMission()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
