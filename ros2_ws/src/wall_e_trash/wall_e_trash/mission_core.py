"""Simple odometry waypoint steering for the existing virtual trash demo.

This is NOT Nav2/path planning, object detection, or Gazebo ground-truth localization.
It preserves the robot model, safety node, topics, and target positions.
"""

import math

WORLD = 'trash_collection'
TARGETS = (
    ('trash_01_blue_bottle', 'blue bottle', 1.8, 0.0),
    ('trash_02_red_can', 'red can', 2.6, 1.6),
    ('trash_03_green_carton', 'green carton', 0.6, 2.1),
    ('trash_04_yellow_paper', 'yellow paper', -1.8, 1.2),
    ('trash_05_cyan_bottle', 'cyan bottle', -1.8, -1.4),
    ('trash_06_orange_carton', 'orange carton', 0.6, -2.0),
)


def wrap_pi(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def heading_and_distance(robot_x, robot_y, robot_yaw, goal_x, goal_y):
    dx, dy = goal_x - robot_x, goal_y - robot_y
    return wrap_pi(math.atan2(dy, dx) - robot_yaw), math.hypot(dx, dy)


def clamp(value, minimum, maximum):
    return max(minimum, min(maximum, value))


def drive_command(heading_error, distance, collection_radius=0.55):
    """Return (linear, angular, reached) for a simulation approach.

    We retain the proven 0.55m virtual pickup radius plus 0.03m tolerance.
    A pickup is permitted ONLY when facing the target within ~7 degrees.
    The robot slows before arrival and makes deliberate alignment turns.
    LiDAR emergency-stop remains in the unchanged /wall_e_obstacle_stop node.
    """
    if not (math.isfinite(heading_error) and math.isfinite(distance)):
        return 0.0, 0.0, False

    heading_error = wrap_pi(heading_error)
    yaw_tolerance = 0.12  # radians ~ 6.9 degrees
    distance_tolerance = 0.03  # avoids floating-point asymptote
    angular = clamp(1.4 * heading_error, -0.55, 0.55)

    # At the virtual pickup distance, carefully face the object first.
    if distance <= collection_radius + distance_tolerance:
        if abs(heading_error) <= yaw_tolerance:
            return 0.0, 0.0, True
        return 0.0, angular, False

    # A large heading error demands a turn in place rather than an arc.
    if abs(heading_error) > 0.25:
        return 0.0, angular, False

    # Gentle forward approach: use nonzero minimum speed so we cannot stall
    # infinitesimally outside the goal, which happened in the first run.
    distance_left = distance - collection_radius
    speed = clamp(0.5 * distance_left, 0.035, 0.14)

    # Slow down further while correcting small heading errors.
    speed *= clamp(1.0 - 1.8 * abs(heading_error), 0.55, 1.0)
    return speed, angular, False
