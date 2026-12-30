"""V8: independent, vision-derived Nav2 navigation + Gazebo virtual collection.

No hardcoded litter coordinates. Color IDs map ONLY to model names for removal.
Movement is opt-in, collection is separately opt-in. Gazebo is required.
"""
import math
import subprocess
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav2_msgs.action import NavigateToPose, Spin
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Int32, String
from tf2_ros import Buffer, TransformException, TransformListener

from wall_e_v7.vision_targets import StableTargets, parse_projection, reached_target
from .mission_core import (COLOR_TO_MODEL, PATROL, WORLD, goal_for_target,
                           nearest_candidate, remove_service_response_ok,
                           safe_patrol_goal, verify_pickup, parse_gz_model_pose,
                           physical_pickup_ok)


class VisionCollect(Node):
    def __init__(self):
        super().__init__('wall_e_v8_vision_collect')
        self.declare_parameter('enable_motion', False)
        self.declare_parameter('enable_collection', False)
        self.enable_motion = bool(self.get_parameter('enable_motion').value)
        self.enable_collection = bool(self.get_parameter('enable_collection').value)
        self.nav = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.spin_action = ActionClient(self, Spin, '/spin')
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.tracker = StableTargets(min_samples=4, max_spread=0.20, ttl=2.5)
        self.last_projection_at = None
        self.has_visible_unfinished = False
        self.latest_view = {}  # color -> (xy, monotonic_rx_time)
        self.done = set()
        self.failures = {}
        self.patrol_index = 0
        self.patrol_failures = 0
        self.scan_steps = 0
        self.max_scan_steps = 12
        self.active = False
        self.goal_kind = None
        self.goal_handle = None
        self.goal_started_at = None
        self.goal_cancelling = False
        self.current = None  # (color, original_estimate_xy)
        self.verify_after = None
        self.verify_deadline = None
        self.next_action = time.monotonic() + 3.0
        self.unstable_since = None
        self.stopped = False
        self.status = 'STARTING: waiting for camera and Nav2'
        self.last_log = None

        self.status_pub = self.create_publisher(String, '/trash/v8/status', 10)
        self.legacy_status_pub = self.create_publisher(String, '/trash/status', 10)
        self.count_pub = self.create_publisher(Int32, '/trash/v8/collected_count', 10)
        self.legacy_count_pub = self.create_publisher(Int32, '/trash/collected_count', 10)
        self.remaining_pub = self.create_publisher(Int32, '/trash/v8/remaining', 10)
        self.current_pub = self.create_publisher(String, '/trash/v8/current_target', 10)
        self.create_subscription(String, '/trash/vision/map_targets', self.on_targets, 10)
        self.create_timer(0.5, self.tick)
        self.say(f'V8 initialized; enable_motion={self.enable_motion}, '
                 f'enable_collection={self.enable_collection}')
        self.get_logger().info('All target coordinates come from V6 camera map projections; '
                               'model names used only for Gazebo removal.')

    def say(self, msg):
        self.status = msg
        if msg != self.last_log:
            self.last_log = msg
            self.get_logger().info(msg)

    def pose(self):
        try:
            tf = self.buffer.lookup_transform('map', 'base_link', Time())
        except TransformException:
            return None
        p, q = tf.transform.translation, tf.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                         1 - 2 * (q.y * q.y + q.z * q.z))
        return p.x, p.y, yaw

    def on_targets(self, msg):
        try:
            stamp, targets = parse_projection(msg.data)
        except (ValueError, TypeError, KeyError, OverflowError) as exc:
            self.get_logger().warning(f'Invalid V6 projection: {exc}',
                                      throttle_duration_sec=8.0)
            return
        now_ros = self.get_clock().now().nanoseconds
        if now_ros <= 0 or stamp > now_ros + 500_000_000 or now_ros - stamp > 2_500_000_000:
            return
        now = time.monotonic()
        self.last_projection_at = now
        self.has_visible_unfinished = False
        for color, x, y in targets:
            if color in self.done or self.failures.get(color, 0) >= 3:
                continue
            self.has_visible_unfinished = True
            self.latest_view[color] = ((x, y), now)
            self.tracker.push(color, x, y, stamp, now)

    def tick(self):
        self.status_pub.publish(String(data=self.status))
        self.legacy_status_pub.publish(String(data='V8 ' + self.status))
        self.count_pub.publish(Int32(data=len(self.done)))
        self.legacy_count_pub.publish(Int32(data=len(self.done)))
        self.remaining_pub.publish(Int32(data=len(COLOR_TO_MODEL) - len(self.done)))
        if len(self.done) == len(COLOR_TO_MODEL):
            if not self.stopped:
                self.stopped = True
                self.say('COMPLETE: 6/6 Gazebo removals confirmed from vision-guided mission')
            return
        if self.stopped:
            return
        if self.active:
            if self.goal_started_at and self.goal_handle is not None and not self.goal_cancelling:
                limit = 24.0 if self.goal_kind == 'spin' else 150.0
                if time.monotonic() - self.goal_started_at > limit:
                    self.goal_cancelling = True
                    self.say(f'CANCEL_TIMEOUT: Nav2 {self.goal_kind} exceeded {limit:.0f}s')
                    self.goal_handle.cancel_goal_async()
            return
        if self.verify_deadline is not None:
            self.verify_target()
            return
        if time.monotonic() < self.next_action:
            return
        pose = self.pose()
        if pose is None:
            self.say('WAITING_LOCALIZATION: map -> base_link unavailable')
            return
        now = time.monotonic()
        if self.last_projection_at is None or now - self.last_projection_at > 4.0:
            self.say('WAITING_VISION_FEED: no fresh /trash/vision/map_targets messages')
            return
        candidates = self.tracker.stable(now)
        color = nearest_candidate(pose, candidates, self.done, self.failures)
        if color:
            self.unstable_since = None
            xy = candidates[color]
            self.current_pub.publish(String(data=f'{color}: estimated map ({xy[0]:.2f}, {xy[1]:.2f})'))
            if not self.enable_motion:
                self.say(f'PREVIEW_ONLY: {color} at ({xy[0]:.2f}, {xy[1]:.2f})')
                return
            if not self.nav.server_is_ready():
                self.say('WAITING_NAV2: navigate_to_pose not ready')
                return
            gx, gy, yaw = goal_for_target(pose, xy)
            self.current = (color, xy)
            self.start_nav('target', gx, gy, yaw)
            return
        self.search(pose, now)

    def start_nav(self, kind, x, y, yaw):
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
        goal.pose.pose.orientation.z = math.sin(yaw / 2)
        goal.pose.pose.orientation.w = math.cos(yaw / 2)
        self.active = True
        self.goal_kind = kind
        self.goal_handle = None
        self.goal_started_at = time.monotonic()
        self.goal_cancelling = False
        if kind == 'target':
            self.say(f'NAVIGATING_VISION: {self.current[0]} toward ({x:.2f},{y:.2f})')
        else:
            self.say(f'PATROLLING: observation point {self.patrol_index + 1}/{len(PATROL)}')
        self.nav.send_goal_async(goal).add_done_callback(self.goal_accepted)

    def goal_accepted(self, future):
        try:
            handle = future.result()
            if handle is None or not handle.accepted:
                self.action_failed('Nav2 rejected goal')
                return
            self.goal_handle = handle
            handle.get_result_async().add_done_callback(self.goal_result)
        except Exception as exc:
            self.action_failed(f'Nav2 goal exception: {exc}')

    def goal_result(self, future):
        kind = self.goal_kind
        self.active = False
        self.goal_handle = None
        self.goal_cancelling = False
        self.goal_started_at = None
        try:
            result = future.result()
            if result.status != GoalStatus.STATUS_SUCCEEDED:
                self.action_failed(f'Nav2 {kind} finished with status {result.status}')
                return
        except Exception as exc:
            self.action_failed(f'Nav2 result failed: {exc}')
            return
        if kind == 'spin':
            self.scan_steps += 1
            self.next_action = time.monotonic() + 2.5
            self.say(f'SCAN_PAUSE: {self.scan_steps}/{self.max_scan_steps} directions')
            return
        if kind == 'patrol':
            self.patrol_index += 1
            self.patrol_failures = 0
            self.scan_steps = 0
            self.next_action = time.monotonic() + 2.5
            self.say(f'PATROL_ARRIVED: resuming camera scan at point {self.patrol_index}')
            return
        if kind != 'target' or not self.current:
            self.action_failed('Unexpected action result state')
            return
        pose = self.pose()
        color, xy = self.current
        if pose is None or not reached_target(*pose, *xy):
            self.target_failed('Target approach did not meet position + heading tolerance')
            return
        if not self.enable_collection:
            self.say(f'REACHED_PREVIEW: {color}, virtual collection DISABLED')
            self.stopped = True
            return
        self.verify_after = time.monotonic()
        self.verify_deadline = self.verify_after + 7.0
        self.say(f'VERIFYING_PICKUP: {color}; need fresh post-arrival camera observation')

    def verify_target(self):
        now = time.monotonic()
        color, original_xy = self.current
        observation = self.latest_view.get(color)
        pose = self.pose()
        if observation and observation[1] >= self.verify_after and pose is not None:
            if verify_pickup(pose, original_xy, observation[0]):
                self.verify_deadline = None
                self.verify_after = None
                self.say(f'COLLECTING: {color} (Gazebo virtual removal request)')
                model_name = COLOR_TO_MODEL[color]
                # Final fail-closed gate: independent Gazebo positions, not camera estimates.
                if not self.confirm_physical_pickup(model_name):
                    self.target_failed('Gazebo confirms robot is not close and facing this object')
                    return
                if self.remove_model(model_name):
                    self.done.add(color)
                    self.current = None
                    self.scan_steps = 0
                    self.next_action = time.monotonic() + 2.0
                    self.say(f'COLLECTED: {color} ({len(self.done)}/6); Gazebo confirmed')
                else:
                    self.target_failed('Gazebo removal service did not confirm success')
                return
        if now > self.verify_deadline:
            self.target_failed('No fresh, aligned camera estimate at pickup pose')

    def gz_model_pose(self, name):
        try:
            result = subprocess.run(
                ['gz', 'model', '-m', name, '--pose'],
                capture_output=True, text=True, timeout=5, check=False)
            if result.returncode != 0:
                self.get_logger().warning(
                    f'Gazebo pose unavailable for {name}: {result.stderr.strip()[:160]}')
                return None
            return parse_gz_model_pose(result.stdout, name)
        except (OSError, subprocess.TimeoutExpired, ValueError) as exc:
            self.get_logger().warning(f'Gazebo pose check failed for {name}: {exc}')
            return None

    def confirm_physical_pickup(self, model_name):
        robot_pose = self.gz_model_pose('wall_e')
        trash_pose = self.gz_model_pose(model_name)
        if robot_pose is None or trash_pose is None:
            self.say(f'PICKUP_BLOCKED: could not verify Gazebo poses for {model_name}')
            return False
        separation = math.hypot(robot_pose[0] - trash_pose[0],
                                robot_pose[1] - trash_pose[1])
        self.get_logger().info(
            f'PICKUP_GROUND_TRUTH: {model_name}, separation={separation:.3f} m')
        if not physical_pickup_ok(robot_pose, trash_pose):
            self.say(f'PICKUP_BLOCKED: {model_name} is {separation:.2f} m away '
                     'or outside forward pickup cone')
            return False
        return True

    def remove_model(self, model):
        # Same Gazebo service that succeeded in the user's V4 simulation.
        # Never use the model's known coordinates to choose a navigation goal.
        request = f'name: "{model}" type: MODEL'
        try:
            result = subprocess.run(
                ['gz', 'service', '-s', f'/world/{WORLD}/remove',
                 '--reqtype', 'gz.msgs.Entity', '--reptype', 'gz.msgs.Boolean',
                 '--timeout', '2500', '--req', request],
                capture_output=True, text=True, timeout=5, check=False)
        except (OSError, subprocess.TimeoutExpired) as exc:
            self.get_logger().error(f'Gazebo service failure: {exc}')
            return False
        good = remove_service_response_ok(result.returncode, result.stdout)
        if not good:
            self.get_logger().warning(
                'Gazebo removal unconfirmed: ' + (result.stdout + result.stderr).strip()[:250])
        return good

    def action_failed(self, why):
        kind = self.goal_kind
        self.active = False
        self.goal_handle = None
        self.goal_started_at = None
        self.goal_cancelling = False
        if kind == 'target':
            self.target_failed(why)
        elif kind == 'patrol':
            self.patrol_failures += 1
            if self.patrol_failures >= 2:
                self.say(f'SKIP_PATROL: waypoint {self.patrol_index + 1}; {why}')
                self.patrol_index += 1
                self.patrol_failures = 0
                self.scan_steps = 0
            else:
                self.say(f'RETRY_PATROL: {why}')
            self.next_action = time.monotonic() + 3.0
        else:
            self.say(f'SPIN_UNAVAILABLE: {why}; stopping search')
            self.stopped = True

    def target_failed(self, why):
        self.active = False
        self.verify_deadline = None
        self.verify_after = None
        if self.current:
            color = self.current[0]
            self.failures[color] = self.failures.get(color, 0) + 1
            n = self.failures[color]
            self.say(f'{"SKIP_TARGET" if n >= 3 else "RETRY_TARGET"}: {color} ({n}/3); {why}')
        else:
            self.say('TARGET_ERROR: ' + why)
        self.current = None
        self.next_action = time.monotonic() + 3.0

    def search(self, pose, now):
        if self.has_visible_unfinished:
            if self.unstable_since is None:
                self.unstable_since = now
            if now - self.unstable_since < 6.0:
                self.say('WAITING_VISION_UNSTABLE: need 4 consistent observations')
                return
        else:
            self.unstable_since = None
        if not self.enable_motion:
            self.say('PREVIEW_ONLY: no stable camera target; movement disabled')
            return
        if self.scan_steps < self.max_scan_steps:
            if not self.spin_action.server_is_ready():
                self.say('WAITING_SPIN: Nav2 /spin not ready')
                return
            self.start_spin()
            return
        if self.patrol_index >= len(PATROL):
            self.say(f'SEARCH_EXHAUSTED: {len(self.done)}/6 confirmed collections; '
                     'patrol + full camera scan complete')
            self.stopped = True
            return
        if not self.nav.server_is_ready():
            self.say('WAITING_NAV2: navigate_to_pose not ready for patrol')
            return
        x, y, yaw = safe_patrol_goal(self.patrol_index, pose)
        self.start_nav('patrol', x, y, yaw)

    def start_spin(self):
        goal = Spin.Goal()
        goal.target_yaw = math.pi / 6
        goal.time_allowance.sec = 12
        goal.time_allowance.nanosec = 0
        self.active = True
        self.goal_kind = 'spin'
        self.goal_handle = None
        self.goal_started_at = time.monotonic()
        self.goal_cancelling = False
        self.say(f'SCANNING: {self.scan_steps + 1}/{self.max_scan_steps}')
        self.spin_action.send_goal_async(goal).add_done_callback(self.goal_accepted)

    def shutdown_safely(self):
        if self.active and self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
        # Same safety stop path used in prior WALL-E Nav2 mission.
        self.create_publisher(TwistStamped, '/cmd_vel_raw', 10).publish(
            TwistStamped(header=self._current_header()))

    def _current_header(self):
        from std_msgs.msg import Header
        msg = Header()
        msg.stamp = self.get_clock().now().to_msg()
        return msg


def main(args=None):
    rclpy.init(args=args)
    node = VisionCollect()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.shutdown_safely()
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
