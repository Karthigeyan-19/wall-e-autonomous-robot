import math
import pytest
from wall_e_nav2.approach import approach_goal, pickup_alignment


def test_standoff_east_target():
    x, y, yaw = approach_goal(0, 0, 0, 1.8, 0, 0.55)
    assert x == pytest.approx(1.25)
    assert y == pytest.approx(0)
    assert yaw == pytest.approx(0)


def test_standoff_from_other_side():
    x, y, yaw = approach_goal(3.0, 0, 0, 1.8, 0, 0.55)
    assert x == pytest.approx(2.35)
    assert y == pytest.approx(0)
    assert abs(abs(yaw) - math.pi) < 1e-9


def test_standoff_diagonal():
    x, y, yaw = approach_goal(0, 0, 0, 1, 1, 0.6)
    assert math.hypot(x - 1, y - 1) == pytest.approx(0.6)
    assert yaw == pytest.approx(math.pi / 4)


def test_pickup_requires_distance_and_heading():
    good, d, e = pickup_alignment(1.2, 0, 0, 1.8, 0)
    assert good and d == pytest.approx(0.6) and e == pytest.approx(0)
    assert not pickup_alignment(0, 0, 0, 1.8, 0)[0]
    assert not pickup_alignment(1.2, 0, math.pi / 2, 1.8, 0)[0]


def test_non_finite_fail_closed():
    assert not pickup_alignment(float('nan'), 0, 0, 1.8, 0)[0]
    with pytest.raises(ValueError):
        approach_goal(0, 0, 0, float('inf'), 0)


def test_collocated_pose_has_valid_heading():
    x, y, yaw = approach_goal(1.8, 0, 0, 1.8, 0)
    assert x == pytest.approx(1.25)
    assert yaw == pytest.approx(0)
