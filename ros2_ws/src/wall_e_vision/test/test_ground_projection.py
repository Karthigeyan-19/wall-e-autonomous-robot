"""ROS-independent camera-to-ground ray geometry tests for V6."""
import math
from wall_e_vision.ground_projection import ground_point, rotate_vector, bbox_contact_pixel


def quat_from_euler(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


OPTICAL_TO_BASE = quat_from_euler(-math.pi / 2, 0, -math.pi / 2)


def test_optical_forward_becomes_base_forward():
    x, y, z = rotate_vector(OPTICAL_TO_BASE, (0, 0, 1))
    assert abs(x - 1) < 1e-6 and abs(y) < 1e-6 and abs(z) < 1e-6


def test_bottom_image_pixel_maps_forward_of_camera():
    # camera at x=0, y=0, z=.71, optical axis level, image 640x480
    result = ground_point(320, 400, 554, 554, 320, 240,
                          (0, 0, .71), OPTICAL_TO_BASE)
    assert result is not None
    x, y, d = result
    assert 2.4 < x < 2.5 and abs(y) < 1e-6 and abs(x-d) < 1e-6


def test_bottom_pixel_to_right_maps_robot_right():
    x, y, _ = ground_point(420, 400, 554, 554, 320, 240,
                           (0, 0, .71), OPTICAL_TO_BASE)
    assert x > 2 and y < 0


def test_horizon_rejected():
    assert ground_point(320, 240, 554, 554, 320, 240,
                        (0, 0, .71), OPTICAL_TO_BASE) is None


def test_rays_behind_camera_rejected():
    assert ground_point(320, 100, 554, 554, 320, 240,
                        (0, 0, .71), OPTICAL_TO_BASE) is None


def test_out_of_range_rejected():
    assert ground_point(320, 255, 554, 554, 320, 240,
                        (0, 0, .71), OPTICAL_TO_BASE) is None


def test_pixel_contact_valid():
    assert bbox_contact_pixel([10, 20, 21, 11]) == (20, 30)


def test_pixel_contact_invalid():
    try:
        bbox_contact_pixel([10, 20, 0, 10])
    except ValueError:
        return
    raise AssertionError('Invalid bounding box accepted')


def test_zero_quaternion_rejected():
    assert ground_point(320, 400, 554, 554, 320, 240,
                        (0, 0, .71), (0, 0, 0, 0)) is None
