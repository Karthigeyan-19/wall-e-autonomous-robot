"""Pure, ROS-independent rules for V9 near-contact pick-and-sort demo.

The colours encode types only in THIS DEMONSTRATION. No ML material classifier.
No litter positions are hard-coded: V6 camera ground projection provides them.
"""
import math

from wall_e_v7.vision_targets import approach_pose, reached_target

WORLD = 'trash_collection'
COLOR_TO_MODEL = {
    'blue': 'trash_01_blue_bottle',
    'red': 'trash_02_red_can',
    'green': 'trash_03_green_carton',
    'yellow': 'trash_04_yellow_paper',
    'cyan': 'trash_05_cyan_bottle',
    'orange': 'trash_06_orange_carton',
}
# Explicit synthetic labels, NOT an AI determination of actual material.
COLOR_TO_CATEGORY = {
    'blue': 'plastic', 'cyan': 'plastic', 'red': 'metal',
    'green': 'paper', 'yellow': 'paper', 'orange': 'paper',
}
BIN_CENTER = {
    'plastic': (-3.65, -2.25), 'metal': (-3.65, 0.0),
    'paper': (-3.65, 2.25),
}
BIN_APPROACH_X = -2.48
# Interior observation points; these are NOT object coordinates.
PATROL = ((0.0, 0.0), (1.2, 1.05), (-1.1, 1.0),
          (-1.1, -1.05), (1.2, -1.05), (0.0, 0.0))


def target_goal(robot_pose, target_xy, standoff=0.46):
    return approach_pose(robot_pose[0], robot_pose[1], *target_xy, standoff)


def close_enough_to_pick(robot_pose, original_xy, fresh_xy):
    if not all(math.isfinite(v) for v in (*robot_pose, *original_xy, *fresh_xy)):
        return False
    if math.dist(original_xy, fresh_xy) > 0.23:
        return False
    # 0.58m is the visual reach envelope of the unmodified arm STL, not 1.08m.
    return reached_target(*robot_pose, *fresh_xy,
                          distance_limit=0.58, angular_limit=0.30)


def bin_goal(category):
    x, y = BIN_CENTER[category]
    return BIN_APPROACH_X, y, math.pi


def bin_arrival_ok(robot_pose, category):
    gx, gy, gyaw = bin_goal(category)
    dx, dy = robot_pose[0] - gx, robot_pose[1] - gy
    da = math.atan2(math.sin(robot_pose[2] - gyaw),
                    math.cos(robot_pose[2] - gyaw))
    return math.hypot(dx, dy) <= 0.23 and abs(da) <= 0.28


def carried_pose(robot_pose):
    x, y, yaw = robot_pose
    return (x + 0.43 * math.cos(yaw), y + 0.43 * math.sin(yaw), 0.43)


def deposited_pose(color):
    x, y = BIN_CENTER[COLOR_TO_CATEGORY[color]]
    heights = {'yellow': 0.13, 'green': 0.18, 'orange': 0.20,
               'blue': 0.20, 'cyan': 0.20, 'red': 0.18}
    return x, y, heights[color]


def patrol_goal(index, robot_pose):
    x, y = PATROL[index]
    return x, y, math.atan2(-y, -x) if abs(x) + abs(y) > 1e-8 else robot_pose[2]


def nearest_target(robot_pose, candidates, done, failed):
    ok = [c for c in candidates if c not in done and failed.get(c, 0) < 3]
    return (min(ok, key=lambda c: math.hypot(candidates[c][0] - robot_pose[0],
                                             candidates[c][1] - robot_pose[1])) if ok else None)


def gazebo_response_ok(return_code, stdout):
    import re
    return return_code == 0 and re.search(r'\bdata\s*:\s*true\b', stdout, re.I) is not None
