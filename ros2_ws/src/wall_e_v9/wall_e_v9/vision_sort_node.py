"""WALL-E V9: vision-guided near-target motion, animated shoulder joints,
visual simulated attachment, transport to category bin and verified deposition.

IMPORTANT: Attachment is emulated through Gazebo set_pose, not contact-force
physics. Category is a labelled demo colour rule, not material recognition AI.
"""
import math
import subprocess
import time
from concurrent.futures import ThreadPoolExecutor

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav2_msgs.action import NavigateToPose, Spin
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import Int32, String, Float64MultiArray
from tf2_ros import Buffer, TransformException, TransformListener

from wall_e_v7.vision_targets import StableTargets, parse_projection
from .mission_core import (WORLD, COLOR_TO_MODEL, COLOR_TO_CATEGORY, PATROL,
                           target_goal, close_enough_to_pick, bin_goal,
                           bin_arrival_ok, carried_pose, deposited_pose,
                           patrol_goal, nearest_target, gazebo_response_ok)


def set_entity_pose(model, xyz):
    """Gazebo UserCommands /set_pose; never remove an object on pickup."""
    x, y, z = xyz
    req = (f'name: "{model}" position: {{x: {x:.5f} y: {y:.5f} z: {z:.5f}}} '
           'orientation: {w: 1}')
    try:
        result = subprocess.run([
            'gz', 'service', '-s', f'/world/{WORLD}/set_pose',
            '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
            '--timeout', '2000', '--req', req,
        ], capture_output=True, text=True, timeout=4, check=False)
        return gazebo_response_ok(result.returncode, result.stdout), (result.stdout + result.stderr)[-250:]
    except (OSError, subprocess.TimeoutExpired) as exc:
        return False, str(exc)


class VisionSort(Node):
    def __init__(self):
        super().__init__('wall_e_v9_vision_sort')
        self.declare_parameter('enable_motion', False)
        self.declare_parameter('enable_sorting', False)
        self.enable_motion = bool(self.get_parameter('enable_motion').value)
        self.enable_sorting = bool(self.get_parameter('enable_sorting').value)
        self.nav = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.spin_action = ActionClient(self, Spin, '/spin')
        self.buffer = Buffer()
        self.tf_listener = TransformListener(self.buffer, self)
        self.tracker = StableTargets(min_samples=4, max_spread=0.20, ttl=2.5)
        self.last_projection_at = None
        self.has_visible_unfinished = False
        self.latest_view = {}
        self.done = set()
        self.failures = {}
        self.current = None  # (colour, xy from V6 camera projection)
        self.goal_kind = None
        self.goal_handle = None
        self.goal_started_at = None
        self.active = False
        self.cancelling = False
        self.verify_after = None
        self.verify_deadline = None
        self.phase = 'SEARCH'
        self.phase_started = time.monotonic()
        self.arm_angles = {}
        self.arm_goal = (0.0, 0.0)
        self.io = ThreadPoolExecutor(max_workers=1, thread_name_prefix='gazebo_pose')
        self.pose_job = None
        self.pose_future = None
        self.last_carry_update = 0.0
        self.patrol_index = 0
        self.patrol_failures = 0
        self.scan_steps = 0
        self.scan_limit = 12
        self.next_action = time.monotonic() + 3.0
        self.unstable_since = None
        self.stopped = False
        self.status = 'STARTING'
        self.last_log = None

        self.arm_pub = self.create_publisher(Float64MultiArray, '/arm_controller/commands', 10)
        self.status_pub = self.create_publisher(String, '/trash/v9/status', 10)
        self.count_pub = self.create_publisher(Int32, '/trash/v9/sorted_count', 10)
        self.remaining_pub = self.create_publisher(Int32, '/trash/v9/remaining', 10)
        self.category_pub = self.create_publisher(String, '/trash/v9/category', 10)
        self.create_subscription(JointState, '/joint_states', self.on_joint_state, 10)
        self.create_subscription(String, '/trash/vision/map_targets', self.on_targets, 10)
        self.create_timer(0.4, self.tick)
        self.say(f'V9 initialized: movement={self.enable_motion}, sorting={self.enable_sorting}; '
                 'colour->material is simulated labels, grip is visual attachment')

    def say(self, message):
        self.status = message
        if message != self.last_log:
            self.last_log = message
            self.get_logger().info(message)

    def pose(self):
        try:
            tf = self.buffer.lookup_transform('map', 'base_link', Time())
        except TransformException:
            return None
        t, q = tf.transform.translation, tf.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                         1 - 2 * (q.y * q.y + q.z * q.z))
        return (t.x, t.y, yaw)

    def on_joint_state(self, msg):
        for name, pos in zip(msg.name, msg.position):
            if name in ('left_arm_joint', 'right_arm_joint'):
                self.arm_angles[name] = float(pos)

    def arm_at_goal(self):
        l = self.arm_angles.get('left_arm_joint')
        r = self.arm_angles.get('right_arm_joint')
        return l is not None and r is not None and abs(l - self.arm_goal[0]) < 0.18 and abs(r - self.arm_goal[1]) < 0.18

    def command_arms(self, a, b):
        self.arm_goal = (a, b)
        self.arm_pub.publish(Float64MultiArray(data=[a, b]))

    def on_targets(self, msg):
        try:
            stamp, targets = parse_projection(msg.data)
        except (ValueError, KeyError, TypeError, OverflowError) as exc:
            self.get_logger().warning(f'Invalid camera projection: {exc}', throttle_duration_sec=8.0)
            return
        ros_now = self.get_clock().now().nanoseconds
        if ros_now <= 0 or stamp > ros_now + 500_000_000 or ros_now - stamp > 2_500_000_000:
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

    def request_pose(self, job, xyz):
        if self.pose_future is not None or self.current is None:
            return False
        self.pose_job = job
        self.pose_future = self.io.submit(set_entity_pose, COLOR_TO_MODEL[self.current[0]], xyz)
        return True

    def finish_pose_job(self):
        if self.pose_future is None or not self.pose_future.done():
            return
        job, future = self.pose_job, self.pose_future
        self.pose_job, self.pose_future = None, None
        try:
            success, details = future.result()
        except Exception as exc:
            success, details = False, repr(exc)
        if not success:
            self.say(f'GAZEBO_POSE_ERROR: {job}: {details}')
            # Never mark an object as sorted if Gazebo rejects its move.
            self.stopped = True
            return
        if job == 'grasp':
            self.phase = 'CARRYING'
            self.phase_started = time.monotonic()
            color = self.current[0]
            category = COLOR_TO_CATEGORY[color]
            self.category_pub.publish(String(data=f'{color} -> {category} (simulation label)'))
            self.say(f'CARRYING: {color} classified as {category} (demo rule)')
            self.start_nav('bin', *bin_goal(category))
        elif job == 'deposit':
            color = self.current[0]
            self.done.add(color)
            self.say(f'SORTED: {color} -> bin_{COLOR_TO_CATEGORY[color]} '
                     f'({len(self.done)}/{len(COLOR_TO_MODEL)})')
            self.current = None
            self.phase = 'SEARCH'
            self.scan_steps = 0
            self.next_action = time.monotonic() + 2.0
        # carry-update: just maintain the pose while Nav2 is moving.

    def tick(self):
        self.status_pub.publish(String(data=self.status))
        self.count_pub.publish(Int32(data=len(self.done)))
        self.remaining_pub.publish(Int32(data=len(COLOR_TO_MODEL)-len(self.done)))
        if self.stopped:
            return
        self.finish_pose_job()
        if self.stopped:
            return
        now = time.monotonic()
        if len(self.done) == len(COLOR_TO_MODEL):
            self.say('COMPLETE: 6/6 objects visibly moved into category bins')
            self.stopped = True
            return
        if self.phase == 'GRASPING':
            self.command_arms(-1.30, 1.30)
            if self.arm_at_goal() and now - self.phase_started >= 1.0:
                p = self.pose()
                if p is not None and self.request_pose('grasp', carried_pose(p)):
                    self.phase = 'GRASP_POSE_PENDING'
                    self.say(f'GRASPING_OBJECT: {self.current[0]} visually attaching')
            elif now - self.phase_started > 12:
                self.say('ARM_CONTROL_ERROR: shoulder joints did not reach commanded grasp angle')
                self.stopped = True
            return
        if self.phase == 'GRASP_POSE_PENDING':
            return
        if self.phase == 'CARRYING':
            self.command_arms(-1.30, 1.30)
            p = self.pose()
            if p is not None and self.pose_future is None and now - self.last_carry_update >= 0.5:
                self.last_carry_update = now
                self.request_pose('carry_update', carried_pose(p))
            # While a bin navigation goal is active, let the action callback drive this phase.
            if self.active:
                self.check_nav_timeout(now)
            return
        if self.phase == 'RELEASING':
            self.command_arms(0.0, 0.0)
            if self.arm_at_goal() and now - self.phase_started >= 0.9:
                if self.request_pose('deposit', deposited_pose(self.current[0])):
                    self.phase = 'DEPOSIT_PENDING'
                    self.say('DEPOSITING: placing object inside correct bin')
            elif now - self.phase_started > 12:
                self.say('ARM_CONTROL_ERROR: shoulder joints did not open at bin')
                self.stopped = True
            return
        if self.phase == 'DEPOSIT_PENDING':
            return
        if self.active:
            self.check_nav_timeout(now)
            return
        if self.verify_deadline is not None:
            self.verify_target(now)
            return
        if now < self.next_action:
            return
        robot = self.pose()
        if robot is None:
            self.say('WAITING_LOCALIZATION: map -> base_link unavailable')
            return
        if self.last_projection_at is None or now - self.last_projection_at > 4.0:
            self.say('WAITING_VISION_FEED: no fresh camera map estimates')
            return
        candidates = self.tracker.stable(now)
        color = nearest_target(robot, candidates, self.done, self.failures)
        if color:
            self.unstable_since = None
            target = candidates[color]
            if not self.enable_motion:
                self.say(f'PREVIEW_ONLY: {color} at {target}')
                return
            if not self.nav.server_is_ready():
                self.say('WAITING_NAV2')
                return
            self.current = (color, target)
            self.start_nav('target', *target_goal(robot, target))
        else:
            self.search(robot, now)

    def check_nav_timeout(self, now):
        if self.goal_handle is not None and not self.cancelling:
            limit = 24 if self.goal_kind == 'spin' else 150
            if self.goal_started_at is not None and now - self.goal_started_at > limit:
                self.cancelling = True
                self.say(f'CANCEL_TIMEOUT: {self.goal_kind} exceeded {limit}s')
                self.goal_handle.cancel_goal_async()

    def start_nav(self, kind, x, y, yaw):
        action = NavigateToPose.Goal()
        action.pose = PoseStamped()
        action.pose.header.frame_id = 'map'
        action.pose.header.stamp = self.get_clock().now().to_msg()
        action.pose.pose.position.x = float(x)
        action.pose.pose.position.y = float(y)
        action.pose.pose.orientation.z = math.sin(yaw / 2)
        action.pose.pose.orientation.w = math.cos(yaw / 2)
        self.active = True
        self.goal_kind = kind
        self.goal_started_at = time.monotonic()
        self.goal_handle = None
        self.cancelling = False
        if kind == 'target':
            self.say(f'APPROACHING: {self.current[0]} closely (0.46m standoff)')
        elif kind == 'bin':
            self.say(f'TO_BIN: transporting {self.current[0]} to {COLOR_TO_CATEGORY[self.current[0]]}')
        else:
            self.say(f'PATROLLING: point {self.patrol_index+1}/{len(PATROL)}')
        self.nav.send_goal_async(action).add_done_callback(self.goal_accepted)

    def goal_accepted(self, future):
        try:
            handle = future.result()
            if not handle or not handle.accepted:
                self.action_failed('Nav2 rejected goal')
                return
            self.goal_handle = handle
            handle.get_result_async().add_done_callback(self.goal_result)
        except Exception as exc:
            self.action_failed(f'Nav2 action error: {exc}')

    def goal_result(self, future):
        kind = self.goal_kind
        self.active = False
        self.goal_handle = None
        self.goal_started_at = None
        self.cancelling = False
        try:
            result = future.result()
            if result.status != GoalStatus.STATUS_SUCCEEDED:
                self.action_failed(f'Nav2 {kind} returned status {result.status}')
                return
        except Exception as exc:
            self.action_failed(f'Nav2 result exception: {exc}')
            return
        if kind == 'spin':
            self.scan_steps += 1
            self.next_action = time.monotonic() + 2.0
            self.say(f'SCAN_PAUSE: {self.scan_steps}/{self.scan_limit} views')
        elif kind == 'patrol':
            self.patrol_index += 1
            self.patrol_failures = 0
            self.scan_steps = 0
            self.next_action = time.monotonic() + 2.5
            self.say('PATROL_ARRIVED: looking for litter')
        elif kind == 'bin':
            if self.pose() is None or not bin_arrival_ok(self.pose(), COLOR_TO_CATEGORY[self.current[0]]):
                self.say('BIN_ALIGNMENT_ERROR: Nav2 arrived but bin approach pose is inaccurate')
                self.stopped = True
                return
            self.phase = 'RELEASING'
            self.phase_started = time.monotonic()
            self.say(f'AT_BIN: opening arms at bin_{COLOR_TO_CATEGORY[self.current[0]]}')
        elif kind == 'target':
            robot = self.pose()
            if robot is None or not close_enough_to_pick(robot, self.current[1], self.current[1]):
                self.target_failed('Did not reach close pickup standoff with aligned heading')
                return
            if not self.enable_sorting:
                self.say(f'REACHED_PREVIEW: {self.current[0]}, arm pickup/sorting disabled')
                self.stopped = True
                return
            self.verify_after = time.monotonic()
            self.verify_deadline = self.verify_after + 8
            self.say(f'VERIFYING_PICKUP_RANGE: {self.current[0]}; robot pose + recent image')
        else:
            self.say('UNEXPECTED_ACTION_KIND')
            self.stopped = True

    def verify_target(self, now):
        color, original = self.current
        observation = self.latest_view.get(color)
        robot = self.pose()
        # The existing horizontal camera cannot see the floor directly beneath
        # WALL-E at 0.46 m range. Accept a previously stable camera estimate
        # from the last 15 seconds, combined with fresh map->base_link pose.
        if observation and now - observation[1] <= 15.0 and robot is not None:
            if close_enough_to_pick(robot, original, observation[0]):
                self.verify_after = self.verify_deadline = None
                self.phase = 'GRASPING'
                self.phase_started = now
                self.say(f'GRASPING: {color}; actuating existing arm meshes')
                return
        if now > self.verify_deadline:
            self.target_failed('No recent stable target observation or inaccurate close-range pose')

    def action_failed(self, reason):
        kind = self.goal_kind
        self.active = False
        self.goal_handle = None
        self.goal_started_at = None
        self.cancelling = False
        if kind == 'bin':
            self.say(f'BIN_NAVIGATION_ERROR: holding object, not depositing: {reason}')
            self.stopped = True
        elif kind == 'target':
            self.target_failed(reason)
        elif kind == 'patrol':
            self.patrol_failures += 1
            if self.patrol_failures >= 2:
                self.patrol_index += 1
                self.scan_steps = 0
                self.patrol_failures = 0
            self.say(f'PATROL_RETRY: {reason}')
            self.next_action = time.monotonic() + 3
        else:
            self.say(f'SPIN_UNAVAILABLE: {reason}')
            self.stopped = True

    def target_failed(self, reason):
        if self.current:
            color = self.current[0]
            self.failures[color] = self.failures.get(color, 0) + 1
            self.say(f'TARGET_RETRY: {color} ({self.failures[color]}/3): {reason}')
        self.current = None
        self.verify_after = self.verify_deadline = None
        self.phase = 'SEARCH'
        self.next_action = time.monotonic() + 3

    def search(self, robot, now):
        if self.has_visible_unfinished:
            if self.unstable_since is None:
                self.unstable_since = now
            if now - self.unstable_since < 6:
                self.say('WAITING_VISION_UNSTABLE')
                return
        else:
            self.unstable_since = None
        if not self.enable_motion:
            self.say('PREVIEW_ONLY: no stable litter target')
            return
        if self.scan_steps < self.scan_limit:
            if not self.spin_action.server_is_ready():
                self.say('WAITING_SPIN')
                return
            goal = Spin.Goal()
            goal.target_yaw = math.pi / 6
            goal.time_allowance.sec = 12
            self.active = True
            self.goal_kind = 'spin'
            self.goal_started_at = time.monotonic()
            self.goal_handle = None
            self.cancelling = False
            self.say(f'SCANNING: {self.scan_steps+1}/{self.scan_limit}')
            self.spin_action.send_goal_async(goal).add_done_callback(self.goal_accepted)
            return
        if self.patrol_index >= len(PATROL):
            self.say(f'SEARCH_EXHAUSTED: {len(self.done)}/{len(COLOR_TO_MODEL)} sorted')
            self.stopped = True
            return
        if not self.nav.server_is_ready():
            self.say('WAITING_NAV2')
            return
        self.start_nav('patrol', *patrol_goal(self.patrol_index, robot))

    def shutdown_safely(self):
        if self.active and self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
        # ROS shutdown must not be blocked by a long-running Gazebo service.
        self.io.shutdown(wait=False, cancel_futures=True)
        self.command_arms(0.0, 0.0)


def main(args=None):
    rclpy.init(args=args)
    node = VisionSort()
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
