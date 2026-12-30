"""Pure planning/validation helpers for WALL-E V8 (no ROS imports).

No litter coordinates appear here. Patrol coordinates are observation positions,
not assumed trash locations. Each uniquely coloured litter object is a demo-only ID.
"""
import math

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


def goal_for_target(robot_pose, xy, standoff=0.65):
    return approach_pose(robot_pose[0], robot_pose[1], xy[0], xy[1], standoff)


def safe_patrol_goal(index, robot_pose):
    x, y = PATROL[index]
    heading = math.atan2(-y, -x) if abs(x) + abs(y) > 1e-8 else robot_pose[2]
    return (x, y, heading)


def verify_pickup(robot_pose, estimated_target, observed_target,
                  max_observation_error=0.38):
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
                          distance_limit=1.08, angular_limit=0.48)


def nearest_candidate(robot_pose, candidates, done, failures, max_failures=3):
    valid = [c for c in candidates if c not in done and failures.get(c, 0) < max_failures]
    if not valid:
        return None
    return min(valid, key=lambda c: math.hypot(candidates[c][0] - robot_pose[0],
                                               candidates[c][1] - robot_pose[1]))


def remove_service_response_ok(return_code, output):
    import re
    return return_code == 0 and re.search(r'\bdata\s*:\s*true\b', output, re.I) is not None
