import math
from wall_e_trash.mission_core import TARGETS, wrap_pi, heading_and_distance, drive_command


def test_six_targets():
    assert len(TARGETS) == 6
    assert len({t[0] for t in TARGETS}) == 6


def test_heading_distance():
    e, d = heading_and_distance(0, 0, 0, 1, 1)
    assert abs(e - math.pi/4) < 1e-9
    assert abs(d - math.sqrt(2)) < 1e-9


def test_turn_in_place_on_large_error():
    l, a, reached = drive_command(math.pi/2, 2.0)
    assert l == 0 and a > 0 and not reached


def test_forward_when_aligned():
    l, a, reached = drive_command(0, 1.2)
    assert 0.03 < l <= 0.14 and a == 0 and not reached


def test_near_goal_aligned_picks_up():
    assert drive_command(0.0, 0.55) == (0.0, 0.0, True)
    assert drive_command(0.0, 0.58)[2] is True


def test_near_goal_wrong_heading_turns_not_picks_up():
    l, a, reached = drive_command(1.0, 0.55)
    assert l == 0 and a > 0 and not reached


def test_no_asymptotic_stall_outside_goal():
    l, a, reached = drive_command(0.0, 0.581)
    assert l > 0.0 and not reached


def test_nonfinite_errors_fail_safe():
    assert drive_command(float('nan'), 1.0) == (0, 0, False)
    assert drive_command(0.0, float('inf')) == (0, 0, False)


def test_wrap_pi():
    assert abs(wrap_pi(3 * math.pi) - math.pi) < 1e-9
