import math
import unittest

from san_de9_autonom.navigation import (
    WaypointFollower, integrate_pose, parse_waypoints, wrap_angle,
)


class NavigationTest(unittest.TestCase):
    def test_straight_and_rotation(self):
        x, y, yaw = integrate_pose(0, 0, math.pi / 2, 1, 0, 2)
        self.assertAlmostEqual(x, 0)
        self.assertAlmostEqual(y, 2)
        self.assertAlmostEqual(yaw, math.pi / 2)
        self.assertEqual(integrate_pose(1, 2, 0, 0, 1, 1), (1, 2, 1))

    def test_circular_arc(self):
        x, y, yaw = integrate_pose(0, 0, 0, 1, 1, math.pi / 2)
        self.assertAlmostEqual(x, 1)
        self.assertAlmostEqual(y, 1)
        self.assertAlmostEqual(yaw, math.pi / 2)
        self.assertAlmostEqual(wrap_angle(3 * math.pi / 2), -math.pi / 2)

    def test_route_parser(self):
        self.assertEqual(parse_waypoints('1,0;1,1'), [(1, 0), (1, 1)])
        for bad in ['', '1,2,3', 'nan,0', '1,inf', '1,0;']:
            with self.assertRaises(ValueError):
                parse_waypoints(bad)

    def test_heading_and_goal(self):
        follower = WaypointFollower([(-1, 0)])
        v, w = follower.update(0, 0, 0)
        self.assertEqual(v, 0)
        self.assertAlmostEqual(abs(w), follower.MAX_ANGULAR)
        self.assertEqual(follower.update(-1, 0, 0), (0, 0))
        self.assertEqual(follower.index, 1)

    def test_route_convergence(self):
        points = [(1, 0), (1, 1), (0, 1), (0, 0)]
        follower = WaypointFollower(points)
        pose = (0, 0, 0)
        for _ in range(600):
            v, w = follower.update(*pose)
            self.assertLessEqual(abs(v), follower.MAX_LINEAR)
            self.assertLessEqual(abs(w), follower.MAX_ANGULAR)
            pose = integrate_pose(*pose, v, w, 0.1)
            if follower.index == len(points):
                break
        self.assertEqual(follower.index, len(points))
        self.assertLessEqual(math.hypot(*pose[:2]), follower.TOLERANCE)


if __name__ == '__main__':
    unittest.main()
