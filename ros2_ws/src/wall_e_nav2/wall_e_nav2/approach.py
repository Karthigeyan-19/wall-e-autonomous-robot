"""Pure geometry for Nav2 standoff goals. No ROS or Gazebo imports."""
import math


def wrap_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def approach_goal(robot_x, robot_y, robot_yaw, target_x, target_y, standoff=0.55):
    """Map-frame pose that stops short of litter and faces its center.

    The robot is not commanded to drive through the litter.  Approach from the
    side where the robot currently stands, and let Nav2 plan a path there.
    """
    if not all(map(math.isfinite, (robot_x, robot_y, robot_yaw, target_x, target_y, standoff))):
        raise ValueError('Non-finite navigation geometry')
    if standoff <= 0.0:
        raise ValueError('Standoff distance must be positive')
    dx, dy = target_x - robot_x, target_y - robot_y
    heading = math.atan2(dy, dx) if math.hypot(dx, dy) > 1e-6 else robot_yaw
    return (target_x - standoff * math.cos(heading),
            target_y - standoff * math.sin(heading), wrap_angle(heading))


def pickup_alignment(robot_x, robot_y, robot_yaw, target_x, target_y,
                     max_distance=0.72, max_yaw_error=0.27):
    """Virtual pickup requires real localized proximity AND heading alignment."""
    dx, dy = target_x - robot_x, target_y - robot_y
    distance = math.hypot(dx, dy)
    if not all(map(math.isfinite, (robot_x, robot_y, robot_yaw, target_x, target_y))):
        return False, float('inf'), float('inf')
    heading = math.atan2(dy, dx) if distance > 1e-6 else robot_yaw
    error = wrap_angle(heading - robot_yaw)
    return distance <= max_distance and abs(error) <= max_yaw_error, distance, error
