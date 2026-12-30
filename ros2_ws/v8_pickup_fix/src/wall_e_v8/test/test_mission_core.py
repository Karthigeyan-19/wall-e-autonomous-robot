import math

from wall_e_v8.mission_core import (
    COLOR_TO_MODEL, PATROL, goal_for_target, nearest_candidate,
    remove_service_response_ok, safe_patrol_goal, verify_pickup,
)


def test_demo_model_identity_mapping_is_unique():
    assert len(COLOR_TO_MODEL) == 6
    assert len(set(COLOR_TO_MODEL.values())) == 6
    assert all(name.startswith('trash_') for name in COLOR_TO_MODEL.values())


def test_patrol_inside_safe_interior():
    assert PATROL
    assert all(abs(x) <= 1.4 and abs(y) <= 1.2 for x, y in PATROL)


def test_approach_uses_observation_coordinates():
    gx, gy, yaw = goal_for_target((0., 0., 0.), (2., 0.))
    assert (round(gx, 2), round(gy, 2), round(yaw, 2)) == (1.50, 0., 0.)


def test_approach_changes_with_camera_estimate():
    goal_a = goal_for_target((0., 0., 0.), (2., 0.))
    goal_b = goal_for_target((0., 0., 0.), (0., 2.))
    assert goal_a != goal_b


def test_nearest_ignores_confirmed_collection():
    candidates = {'blue': (0.5, 0.), 'red': (1.3, 0.)}
    assert nearest_candidate((0., 0., 0.), candidates, {'blue'}, {}) == 'red'


def test_nearest_ignores_failed_target():
    candidates = {'blue': (0.5, 0.), 'red': (1.3, 0.)}
    assert nearest_candidate((0., 0., 0.), candidates, set(), {'blue': 3}) == 'red'


def test_no_candidates_returns_none():
    assert nearest_candidate((0., 0., 0.), {}, set(), {}) is None


def test_positive_pickup_alignment():
    # Robot is 50 cm behind a camera-derived object, facing it.
    assert verify_pickup((0., 0., 0.), (0.50, 0.), (0.51, 0.01))


def test_pickup_rejects_false_lookalike_far_from_estimate():
    assert not verify_pickup((0., 0., 0.), (0.65, 0.), (1.3, 0.))


def test_pickup_rejects_wrong_orientation():
    assert not verify_pickup((0., 0., math.pi), (0.65, 0.), (0.65, 0.))


def test_pickup_rejects_too_far():
    assert not verify_pickup((0., 0., 0.), (1.25, 0.), (1.25, 0.))


def test_pickup_rejects_nan():
    assert not verify_pickup((0., 0., 0.), (0.65, 0.), (float('nan'), 0.))


def test_gazebo_remove_requires_explicit_true_ack():
    assert remove_service_response_ok(0, 'data: true')
    assert remove_service_response_ok(0, 'data : true\n')
    assert not remove_service_response_ok(0, 'data: false')
    assert not remove_service_response_ok(1, 'data: true')
    assert not remove_service_response_ok(0, '')


def test_patrol_orientation_to_center():
    x, y, yaw = safe_patrol_goal(1, (0., 0., 0.))
    assert (x, y) == PATROL[1]
    assert math.isclose(yaw, math.atan2(-y, -x))
