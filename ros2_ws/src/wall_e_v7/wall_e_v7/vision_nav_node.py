"""V7 staged vision -> Nav2 goal experiment.

Never deletes Gazebo models and never issues wheel commands directly.
Enable actual navigation explicitly with --ros-args -p enable_motion:=true.
The fixed-coordinate mission must not run at the same time.
"""
import math
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose, Spin
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Int32, String
from tf2_ros import Buffer, TransformException, TransformListener

from .vision_targets import StableTargets, approach_pose, parse_projection, reached_target


class VisionNav(Node):
    def __init__(self):
        super().__init__('wall_e_v7_vision_nav')
        self.declare_parameter('enable_motion', False)
        self.enable_motion = bool(self.get_parameter('enable_motion').value)
        self.declare_parameter('enable_search', False)
        self.enable_search = bool(self.get_parameter('enable_search').value)
        self.declare_parameter('max_scan_steps', 12)
        self.max_scan_steps = max(1, min(12, int(self.get_parameter('max_scan_steps').value)))
        self.client = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.spin_client = ActionClient(self, Spin, '/spin')
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.tracker = StableTargets()
        self.last_clock_ns = 0
        self.last_projection_at = None
        self.last_unvisited_count = 0
        self.last_bad_projection_at = None
        self.scan_steps = 0
        self.search_disabled = False
        self.spin_goal_handle = None
        self.active = False
        self.goal_handle = None
        self.current = None
        self.visited = set()
        self.retries = {}
        self.next_action = time.monotonic() + 3.0
        self.message = 'WAITING_VISION: need stable map projections'
        self.last_logged = None
        self.status_pub = self.create_publisher(String, '/trash/v7/status', 10)
        self.visited_pub = self.create_publisher(Int32, '/trash/v7/visited_count', 10)
        self.candidate_pub = self.create_publisher(String, '/trash/v7/candidate', 10)
        self.create_subscription(String, '/trash/vision/map_targets', self.on_targets, 10)
        self.create_timer(0.5, self.tick)
        self.say('V7 vision Nav2 goal experiment. Movement enabled: ' + str(self.enable_motion)
                 + ', searching enabled: ' + str(self.enable_search))
        self.say('Vision positions are approximate; V7 does not remove or collect models.')

    def say(self, text):
        self.message = text
        if self.last_logged != text:
            self.last_logged = text
            self.get_logger().info(text)

    def on_targets(self, msg):
        try:
            stamp, targets = parse_projection(msg.data)
        except (ValueError, TypeError, KeyError, OverflowError) as exc:
            self.last_bad_projection_at = time.monotonic()
            self.get_logger().warn(f'Ignoring invalid map targets: {exc}',
                                   throttle_duration_sec=8.0)
            return
        now = self.get_clock().now().nanoseconds
        # Require simulated ROS timestamp. Clock reset on relaunch is allowed.
        if now <= 0 or stamp > now + 500000000 or now - stamp > 2500000000:
            return
        self.last_clock_ns = now
        wall_time = time.monotonic()
        self.last_projection_at = wall_time
        self.last_unvisited_count = sum(1 for color, _, _ in targets
                                        if color not in self.visited and self.retries.get(color, 0) < 3)
        for color, x, y in targets:
            if color not in self.visited and self.retries.get(color, 0) < 3:
                self.tracker.push(color, x, y, stamp, wall_time)

    def robot_pose(self):
        try:
            transform = self.buffer.lookup_transform('map', 'base_link', Time())
        except TransformException:
            return None
        p, q = transform.transform.translation, transform.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return p.x, p.y, yaw

    def tick(self):
        self.status_pub.publish(String(data=self.message))
        self.visited_pub.publish(Int32(data=len(self.visited)))
        if self.active or time.monotonic() < self.next_action:
            return
        pose = self.robot_pose()
        if pose is None:
            self.say('WAITING_LOCALIZATION: map -> base_link TF unavailable')
            return
        candidates = {
            color: xy for color, xy in self.tracker.stable(time.monotonic()).items()
            if color not in self.visited and self.retries.get(color, 0) < 3
        }
        if not candidates:
            self.on_no_candidates()
            return
        color = min(candidates, key=lambda c: math.hypot(
            candidates[c][0] - pose[0], candidates[c][1] - pose[1]))
        x, y = candidates[color]
        self.candidate_pub.publish(String(data=f'{color}: x={x:.2f}, y={y:.2f}'))
        if not self.enable_motion:
            self.say(f'PREVIEW_ONLY: {color} at map ({x:.2f}, {y:.2f}); no movement')
            return
        if not self.client.server_is_ready():
            self.say('WAITING_NAV2: NavigateToPose action server not ready')
            return
        gx, gy, gyaw = approach_pose(pose[0], pose[1], x, y)
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = gx
        goal.pose.pose.position.y = gy
        goal.pose.pose.orientation.z = math.sin(gyaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(gyaw / 2.0)
        self.active = True
        self.current = (color, x, y)
        self.say(f'NAVIGATING_VISION: {color}, goal ({gx:.2f}, {gy:.2f})')
        self.client.send_goal_async(goal).add_done_callback(self.on_goal_accepted)

    def on_goal_accepted(self, future):
        try:
            handle = future.result()
            if not handle or not handle.accepted:
                self.fail('Nav2 rejected the vision-derived goal')
                return
            self.goal_handle = handle
            handle.get_result_async().add_done_callback(self.on_result)
        except Exception as exc:
            self.fail(f'Nav2 send goal failed: {exc}')

    def on_result(self, future):
        self.active = False
        try:
            result = future.result()
        except Exception as exc:
            self.fail(f'Nav2 result unavailable: {exc}')
            return
        if result.status != GoalStatus.STATUS_SUCCEEDED:
            self.fail(f'Nav2 returned status {result.status}')
            return
        pose = self.robot_pose()
        color, x, y = self.current
        if pose is None or not reached_target(*pose, x, y):
            self.fail('Vision-derived approach not within position/heading tolerance')
            return
        self.visited.add(color)
        self.scan_steps = 0
        self.say(f'REACHED_VISION_TARGET: {color}; visited {len(self.visited)}/6. '
                 'No trash was removed in V7.')
        self.next_action = time.monotonic() + 2.0

    def on_no_candidates(self):
        now = time.monotonic()
        # Never rotate blindly when the V6 map-localization feed is missing.
        if self.last_projection_at is None or now - self.last_projection_at > 4.0:
            self.say('WAITING_VISION_FEED: no fresh /trash/vision/map_targets messages')
            return
        if self.last_unvisited_count:
            # We have detected an object but it has not met the 4-sample
            # / 20-cm stability requirement. A scan would make this worse.
            self.say('WAITING_VISION_UNSTABLE: detections are not yet stable')
            return
        if not (self.enable_motion and self.enable_search):
            self.say('WAITING_VISION_EMPTY: no unvisited visible litter; search disabled')
            return
        if self.search_disabled:
            self.say('SEARCH_UNAVAILABLE: Nav2 spin rejected or failed; stopped safely')
            return
        if self.scan_steps >= self.max_scan_steps:
            self.say('SEARCH_EXHAUSTED: scanned full circle; no new visible targets')
            return
        if not self.spin_client.server_is_ready():
            self.say('WAITING_SPIN_SERVER: Nav2 /spin action unavailable')
            return
        self.start_scan()

    def start_scan(self):
        # Nav2's spin behavior checks costmap collision. No raw motor commands.
        goal = Spin.Goal()
        goal.target_yaw = math.pi / 6.0  # 30 degrees per step, at most one turn
        goal.time_allowance.sec = 12
        goal.time_allowance.nanosec = 0
        self.active = True
        self.say(f'SCANNING: step {self.scan_steps + 1}/{self.max_scan_steps}')
        self.spin_client.send_goal_async(goal).add_done_callback(self.on_spin_accepted)

    def on_spin_accepted(self, future):
        try:
            handle = future.result()
            if not handle or not handle.accepted:
                self.search_failed('spin goal rejected')
                return
            self.spin_goal_handle = handle
            handle.get_result_async().add_done_callback(self.on_spin_result)
        except Exception as exc:
            self.search_failed(f'spin action unavailable: {exc}')

    def on_spin_result(self, future):
        try:
            result = future.result()
            if result.status != GoalStatus.STATUS_SUCCEEDED:
                self.search_failed(f'Nav2 spin status {result.status}')
                return
        except Exception as exc:
            self.search_failed(f'spin failed: {exc}')
            return
        self.active = False
        self.spin_goal_handle = None
        self.scan_steps += 1
        # Stay at each viewing angle long enough for 4 camera frames to agree.
        self.next_action = time.monotonic() + 2.5
        self.say(f'SCAN_PAUSE: angle {self.scan_steps}/{self.max_scan_steps}, checking camera')

    def search_failed(self, reason):
        self.active = False
        self.spin_goal_handle = None
        self.search_disabled = True
        self.say('SEARCH_UNAVAILABLE: ' + reason)

    def fail(self, reason):
        self.active = False
        if self.current:
            color = self.current[0]
            self.retries[color] = self.retries.get(color, 0) + 1
            if self.retries[color] >= 3:
                self.say(f'SKIPPING {color}: {reason}; 3 unsuccessful approaches')
            else:
                self.say(f'RETRY {color}: {reason}')
        else:
            self.say('ERROR: ' + reason)
        self.next_action = time.monotonic() + 3.0


def main(args=None):
    rclpy.init(args=args)
    node = VisionNav()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.goal_handle and node.active:
            node.goal_handle.cancel_goal_async()
        if node.spin_goal_handle and node.active:
            node.spin_goal_handle.cancel_goal_async()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
