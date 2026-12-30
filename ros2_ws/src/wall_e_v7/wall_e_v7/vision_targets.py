"""Pure, testable filters for projected camera targets (no ROS dependencies)."""
from collections import defaultdict, deque
import json
import math
import statistics

COLORS = frozenset(('red', 'green', 'blue', 'cyan', 'yellow', 'orange'))


def parse_projection(raw):
    """Return (image_stamp_ns, [(color,x,y),...]); reject non-V6 estimates."""
    data = json.loads(raw)
    if data.get('frame_id') != 'map':
        raise ValueError('Expected map frame')
    stamp = data.get('image_stamp', {})
    sec, ns = int(stamp['sec']), int(stamp['nanosec'])
    if sec < 0 or not 0 <= ns < 1000000000:
        raise ValueError('Invalid camera timestamp')
    candidates = []
    for target in data.get('targets', [])[:32]:
        color = target.get('color')
        xy = target.get('map_xy')
        if color not in COLORS or not isinstance(xy, (list, tuple)) or len(xy) != 2:
            continue
        x, y = float(xy[0]), float(xy[1])
        if not math.isfinite(x) or not math.isfinite(y):
            continue
        if not (-4.1 <= x <= 4.1 and -3.1 <= y <= 3.1):
            continue
        if target.get('method') != 'ground_plane_ray_intersection':
            continue
        candidates.append((color, x, y))
    return sec * 1000000000 + ns, candidates


class StableTargets:
    """Conservative median filter; separate evidence for each litter colour.

    This demo assumes one litter object per distinctive color. It is not a
    multi-object tracker and must not be used for duplicate-colour objects.
    """
    def __init__(self, min_samples=4, max_spread=0.20, ttl=2.5):
        self.min_samples = min_samples
        self.max_spread = max_spread
        self.ttl = ttl
        self.samples = defaultdict(lambda: deque(maxlen=12))
        self.last_stamp = {}

    def push(self, color, x, y, stamp_ns, now):
        if color not in COLORS or self.last_stamp.get(color) == stamp_ns:
            return
        self.last_stamp[color] = stamp_ns
        self.samples[color].append((now, x, y))

    def stable(self, now):
        found = {}
        for color, history in self.samples.items():
            recent = [(x, y) for t, x, y in history if 0 <= now - t <= self.ttl]
            if len(recent) < self.min_samples:
                continue
            x = statistics.median(p[0] for p in recent)
            y = statistics.median(p[1] for p in recent)
            spread = max(math.hypot(px - x, py - y) for px, py in recent)
            if spread <= self.max_spread:
                found[color] = (x, y)
        return found


def approach_pose(robot_x, robot_y, target_x, target_y, standoff=0.65):
    if not all(math.isfinite(v) for v in (robot_x, robot_y, target_x, target_y)):
        raise ValueError('Invalid approach geometry')
    if standoff < 0.45:
        raise ValueError('Unsafe standoff')
    yaw = math.atan2(target_y - robot_y, target_x - robot_x)
    return (target_x - standoff * math.cos(yaw),
            target_y - standoff * math.sin(yaw), yaw)


def reached_target(robot_x, robot_y, robot_yaw, target_x, target_y,
                   distance_limit=0.92, angular_limit=0.35):
    dx, dy = target_x - robot_x, target_y - robot_y
    distance = math.hypot(dx, dy)
    yaw = math.atan2(dy, dx) if distance > 1e-6 else robot_yaw
    yaw_error = math.atan2(math.sin(yaw - robot_yaw), math.cos(yaw - robot_yaw))
    return distance <= distance_limit and abs(yaw_error) <= angular_limit
