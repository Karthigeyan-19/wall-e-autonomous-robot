"""Pure pinhole camera geometry used by the V6 *read-only* map estimator.

All transforms must be map <- camera_optical_frame. Camera ray uses ROS optical
convention: +Z forward, +X right, +Y down. Requires calibrated intrinsics and a
flat z=0 floor; cannot localize floating objects or classify real trash.
"""
import math


def rotate_vector(q, vector):
    """Quaternion (x,y,z,w) rotates a vector, rejecting invalid transforms."""
    if not all(math.isfinite(float(a)) for a in (*q, *vector)):
        raise ValueError('Non-finite transform or ray')
    x, y, z, w = map(float, q)
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm < 1e-9:
        raise ValueError('Invalid quaternion')
    x, y, z, w = (v / norm for v in (x, y, z, w))
    vx, vy, vz = vector
    # Quaternion-vector rotation: v + w * t + cross(q_xyz,t), t=2*cross(q_xyz,v)
    tx, ty, tz = 2 * (y * vz - z * vy), 2 * (z * vx - x * vz), 2 * (x * vy - y * vx)
    return (vx + w * tx + y * tz - z * ty,
            vy + w * ty + z * tx - x * tz,
            vz + w * tz + x * ty - y * tx)


def ground_point(u, v, fx, fy, cx, cy, origin, q,
                 floor_z=0.0, min_range=0.25, max_range=6.0):
    """Intersect a pixel ray with z=floor_z. Return (x,y,range) or None.

    None is returned for rays at/above horizon, behind camera, or too far away.
    Origin is camera position in map frame; q is map<-optical rotation.
    """
    vals = (u, v, fx, fy, cx, cy, *origin, floor_z, min_range, max_range)
    if not all(math.isfinite(float(a)) for a in vals):
        return None
    if fx <= 0 or fy <= 0 or min_range < 0 or max_range <= min_range:
        return None
    ray = ((u-cx) / fx, (v-cy) / fy, 1.0)
    try:
        dx, dy, dz = rotate_vector(q, ray)
    except ValueError:
        return None
    if dz >= -0.035:  # Near-horizon intersections are unstable.
        return None
    travel = (floor_z - origin[2]) / dz
    if travel <= 0:
        return None
    x, y = origin[0] + travel * dx, origin[1] + travel * dy
    distance = math.hypot(x-origin[0], y-origin[1])
    if distance < min_range or distance > max_range:
        return None
    return (x, y, distance)


def bbox_contact_pixel(bbox):
    """Approximate ground contact from bottom-center of segmented blob."""
    x, y, w, h = bbox
    if not all(math.isfinite(float(k)) for k in bbox) or w < 1 or h < 1:
        raise ValueError('Invalid bbox')
    return (x + (w-1) / 2.0, y + h - 1.0)
