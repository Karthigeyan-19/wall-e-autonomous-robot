"""Pure planning/validation helpers for WALL-E V8 (no ROS imports).

No litter coordinates appear here. Patrol coordinates are observation positions,
not assumed trash locations. Each uniquely coloured litter object is a demo-only ID.
"""
import math
import re

from wall_e_v7.vision_targets import approach_pose, reached_target

# Object identity for Gazebo removal ONLY. The camera estimates every target's XY.
COLOR_TO_MODEL = {
    'blue': 'trash_01_blue_bottle',
    'red': 'trash_02_red_can',
    'green': 'trash_03_green_carton',
    'yellow': 'trash_04_yellow_paper',
    'cyan': 'trash_05_cyan_bottle',
    'orange': 'trash_06_orange_carton',
}
WORLD = 'trash_collection'

# Conservative interior observation points, not litter coordinates.
# Nav2 decides actual collision-aware paths to each observation point.
PATROL = (
    (0.0, 0.0),
    (1.35, 1.10),
    (-1.35, 1.10),
    (-1.35, -1.10),
    (1.35, -1.10),
    (0.0, 0.0),
)


def goal_for_target(robot_pose, xy, standoff=0.50):
    return approach_pose(robot_pose[0], robot_pose[1], xy[0], xy[1], standoff)


def safe_patrol_goal(index, robot_pose):
    x, y = PATROL[index]
    heading = math.atan2(-y, -x) if abs(x) + abs(y) > 1e-8 else robot_pose[2]
    return (x, y, heading)


def verify_pickup(robot_pose, estimated_target, observed_target,
                  max_observation_error=0.25):
    """Nav2 reached, target still visible at the approach, close, and faced.

    Camera observation must additionally have arrived AFTER reaching the goal,
    which the ROS node enforces using a monotonic received-at timestamp.
    """
    if any(not math.isfinite(v) for v in (*robot_pose, *estimated_target, *observed_target)):
        return False
    if math.hypot(observed_target[0] - estimated_target[0],
                  observed_target[1] - estimated_target[1]) > max_observation_error:
        return False
    return reached_target(*robot_pose, *observed_target,
                          distance_limit=0.64, angular_limit=0.32)


def nearest_candidate(robot_pose, candidates, done, failures, max_failures=3):
    valid = [c for c in candidates if c not in done and failures.get(c, 0) < max_failures]
    if not valid:
        return None
    return min(valid, key=lambda c: math.hypot(candidates[c][0] - robot_pose[0],
                                               candidates[c][1] - robot_pose[1]))


def remove_service_response_ok(return_code, output):
    import re
    return return_code == 0 and re.search(r'\bdata\s*:\s*true\b', output, re.I) is not None


# Gazebo-truth guard: do not remove a model based on camera coordinates alone.
# Gazebo Sim 8's `gz model -m <name> --pose` prints world-space XYZ / RPY.
def parse_gz_model_pose(output, model_name):
    if not re.search(r'(?m)^\s*-\s*Name:\s*' + re.escape(model_name) + r'\s*$', output):
        raise ValueError('Gazebo response did not identify requested model')
    marker = re.search(r'-\s*Pose\s*\[\s*XYZ\s*\(m\)\s*\]\s*'
                       r'\[\s*RPY\s*\(rad\)\s*\]\s*:\s*\n'
                       r'\s*\[([^]\n]+)\]\s*\n\s*\[([^]\n]+)\]',
                       output)
    if marker is None:
        raise ValueError('Gazebo model pose missing or unrecognized')
    try:
        xyz = [float(v.strip()) for v in marker.group(1).split('|')]
        rpy = [float(v.strip()) for v in marker.group(2).split('|')]
    except ValueError as exc:
        raise ValueError('Malformed model pose') from exc
    if len(xyz) != 3 or len(rpy) != 3 or not all(math.isfinite(v) for v in xyz + rpy):
        raise ValueError('Invalid model pose')
    return xyz[0], xyz[1], rpy[2]


def physical_pickup_ok(robot, target, max_distance=0.62, max_heading_error=0.35):
    """Check robot and specific litter model in the SAME Gazebo world frame.

    This limits a simulated pickup to the area immediately in front of WALL-E;
    it does not constitute physical grasping.
    """
    if not all(math.isfinite(v) for v in (*robot, *target)):
        return False
    dx, dy = target[0] - robot[0], target[1] - robot[1]
    distance = math.hypot(dx, dy)
    if distance > max_distance:
        return False
    if distance < 0.02:
        return False  # overlapping / bad pose, not an intended approach
    bearing = math.atan2(dy, dx)
    error = math.atan2(math.sin(bearing - robot[2]),
                       math.cos(bearing - robot[2]))
    return abs(error) <= max_heading_error
