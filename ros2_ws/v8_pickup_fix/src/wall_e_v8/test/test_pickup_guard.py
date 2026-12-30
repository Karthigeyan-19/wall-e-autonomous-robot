import math
import pytest
from wall_e_v8.mission_core import (goal_for_target, verify_pickup,
   parse_gz_model_pose, physical_pickup_ok)

EXAMPLE = '''Requesting state for world [trash_collection]...\n\nModel: [8]\n\n- Name: wall_e\n\n- Pose [ XYZ (m) ] [ RPY (rad) ]:\n\n[1.250000 | -0.250000 | 0.360000]\n\n[0.000000 | 0.000000 | 1.570796]\n'''

def test_parser_model_name_and_pose():
    assert parse_gz_model_pose(EXAMPLE, 'wall_e') == (1.25, -0.25, 1.570796)

@pytest.mark.parametrize('model', ['wall', 'trash_01_blue_bottle'])
def test_parser_reject_wrong_model(model):
    with pytest.raises(ValueError): parse_gz_model_pose(EXAMPLE, model)

def test_parser_reject_bad_values():
    with pytest.raises(ValueError):
        parse_gz_model_pose(EXAMPLE.replace('1.250000','nan'), 'wall_e')

def test_correct_standoff():
    gx,gy,yaw = goal_for_target((0,0,0),(2,0))
    assert math.isclose(gx, 1.5) and math.isclose(gy,0) and yaw==0

def test_verify_rejects_distant_detection():
    assert not verify_pickup((0,0,0), (1,0), (1,0))

def test_verify_accepts_tight_camera_target():
    assert verify_pickup((0,0,0),(.5,0),(.51,.02))

def test_physical_pickup_accepts_in_front():
    assert physical_pickup_ok((0,0,0),(.51,0,0))

def test_physical_pickup_rejects_far_even_if_camera_reported_near():
    assert not physical_pickup_ok((0,0,0),(1.10,0,0))

def test_physical_pickup_rejects_side_and_behind():
    assert not physical_pickup_ok((0,0,0),(0,.30,0))
    assert not physical_pickup_ok((0,0,0),(-.30,0,0))

def test_physical_pickup_rejects_missing_or_overlapping_pose():
    assert not physical_pickup_ok((0,0,0),(0,0,0))
    assert not physical_pickup_ok((0,0,0),(float('nan'),0,0))
