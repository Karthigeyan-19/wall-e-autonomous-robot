"""Pure geometry and policy tests for V9; do not require Gazebo running."""
import math
import unittest

from wall_e_v9.mission_core import (
    COLOR_TO_CATEGORY, COLOR_TO_MODEL, BIN_CENTER, target_goal,
    close_enough_to_pick, bin_goal, bin_arrival_ok, carried_pose,
    deposited_pose, patrol_goal, gazebo_response_ok, nearest_target)


class TestMissionCore(unittest.TestCase):
    def test_six_objects_three_categories(self):
        self.assertEqual(len(COLOR_TO_MODEL), 6)
        self.assertEqual(len(BIN_CENTER), 3)
        self.assertEqual(set(COLOR_TO_CATEGORY), set(COLOR_TO_MODEL))
        self.assertEqual(sorted(COLOR_TO_CATEGORY.values()).count('plastic'), 2)
        self.assertEqual(sorted(COLOR_TO_CATEGORY.values()).count('metal'), 1)
        self.assertEqual(sorted(COLOR_TO_CATEGORY.values()).count('paper'), 3)

    def test_close_goal(self):
        goal = target_goal((0,0,0), (2,0))
        self.assertAlmostEqual(goal[0], 1.54, places=6)
        self.assertAlmostEqual(goal[1], 0, places=6)

    def test_refuse_long_distance_magic_pickup(self):
        self.assertFalse(close_enough_to_pick((0,0,0), (.90,0), (.90,0)))
        self.assertFalse(close_enough_to_pick((0,0,0), (.60,0), (.60,0)))
        self.assertTrue(close_enough_to_pick((0,0,0), (.44,0), (.44,0)))

    def test_refuse_wrong_orientation(self):
        self.assertFalse(close_enough_to_pick((0,0,math.pi/2), (.45,0), (.45,0)))

    def test_refuse_stale_target_mismatch(self):
        self.assertFalse(close_enough_to_pick((0,0,0), (.44,0), (.70,0)))

    def test_bin_arrival_gate(self):
        for c in BIN_CENTER:
            self.assertTrue(bin_arrival_ok(bin_goal(c), c))
            self.assertFalse(bin_arrival_ok((1,1,0), c))

    def test_correct_bin_deposit_points(self):
        for c in COLOR_TO_MODEL:
            p = deposited_pose(c)
            self.assertEqual(p[:2], BIN_CENTER[COLOR_TO_CATEGORY[c]])
            self.assertGreater(p[2], 0)

    def test_carry_rotation(self):
        self.assertAlmostEqual(carried_pose((1,2,math.pi/2))[1],2.43,places=6)

    def test_gazebo_result_check(self):
        self.assertTrue(gazebo_response_ok(0,'data: true'))
        self.assertFalse(gazebo_response_ok(0,'data: false'))
        self.assertFalse(gazebo_response_ok(1,'data: true'))

    def test_nearest_fails_closed(self):
        self.assertEqual(nearest_target((0,0,0),{'red':(1,0),'blue':(.5,0)},set(),{}),'blue')
        self.assertIsNone(nearest_target((0,0,0),{'blue':(.5,0)},{'blue'},{}))
        self.assertIsNone(nearest_target((0,0,0),{'blue':(.5,0)},set(),{'blue':3}))

    def test_patrol_well_defined(self):
        x,y,yaw=patrol_goal(0,(0,0,0))
        self.assertEqual((x,y),(0.0,0.0))
        self.assertTrue(math.isfinite(yaw))


if __name__ == '__main__':
    unittest.main()
