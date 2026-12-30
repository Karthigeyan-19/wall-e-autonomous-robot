import json
import math
import pytest
from wall_e_v7.vision_targets import (parse_projection, StableTargets,
                                      approach_pose, reached_target)


def msg(targets, stamp=(10, 500)):
    return json.dumps({'frame_id': 'map',
                       'image_stamp': {'sec': stamp[0], 'nanosec': stamp[1]},
                       'targets': targets})


def target(color='blue', xy=(1.8, 0.1)):
    return {'color': color, 'map_xy': list(xy),
            'method': 'ground_plane_ray_intersection'}


def test_parse_good():
    assert parse_projection(msg([target()])) == (10000000500, [('blue', 1.8, 0.1)])


def test_wrong_frame_rejected():
    with pytest.raises(ValueError):
        parse_projection(json.dumps({'frame_id': 'odom', 'image_stamp': {'sec': 1, 'nanosec': 2}}))


def test_nonfinite_out_of_bounds_filtered():
    assert parse_projection(msg([target(xy=(float('nan'), 1)), target(xy=(99, 0))]))[1] == []


def test_wrong_projection_method_filtered():
    assert parse_projection(msg([{'color': 'blue', 'map_xy': [1, 1]}]))[1] == []


def test_track_needs_four_fresh_observations():
    t = StableTargets()
    for i in range(3):
        t.push('red', 1, 1, i, now=4 + i * 0.1)
    assert t.stable(4.3) == {}
    t.push('red', 1.02, 0.99, 3, 4.3)
    assert 'red' in t.stable(4.3)
    assert 'red' not in t.stable(9)


def test_stamp_deduped():
    t = StableTargets()
    for i in range(4):
        t.push('red', 1, 1, 1, 4.0 + i * 0.1)
    assert t.stable(4.4) == {}


def test_spread_rejected():
    t = StableTargets()
    for i, x in enumerate([1, 1, 1.01, 3.0]):
        t.push('orange', x, 0, i, 1 + i * 0.1)
    assert 'orange' not in t.stable(1.5)


def test_approach_standoff():
    x, y, yaw = approach_pose(0, 0, 2, 0, 0.65)
    assert math.isclose(x, 1.35)
    assert math.isclose(y, 0)
    assert yaw == 0


def test_reached():
    assert reached_target(0, 0, 0, 0.7, 0)
    assert not reached_target(0, 0, 1.5, 0.7, 0)
    assert not reached_target(0, 0, 0, 1.5, 0)


def test_unsafe_standoff():
    with pytest.raises(ValueError):
        approach_pose(0, 0, 2, 0, 0.1)
