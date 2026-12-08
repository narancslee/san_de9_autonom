import math
import unittest

from san_de9_autonom.avoidance import AvoidingFollower
from san_de9_autonom.navigation import integrate_pose
from san_de9_autonom.world import (
    SCAN_COUNT, SCAN_MIN, SCAN_STEP, WORLDS, clearance, scan_ranges,
)


class AvoidanceTest(unittest.TestCase):
    def test_scan_geometry(self):
        ranges = scan_ranges(0, 0, 0, WORLDS['single'])
        self.assertEqual(len(ranges), SCAN_COUNT)
        self.assertAlmostEqual(ranges[SCAN_COUNT//2], 0.9)
        self.assertTrue(math.isinf(ranges[0]))
        self.assertTrue(all(math.isinf(r) for r in scan_ranges(0, 0, 0, ())))

    def test_routes_without_collision_guard(self):
        for world, goal in [('single', (2.6, 0)), ('double', (3.7, 0)),
                            ('single', (2.6, 0.6))]:
            with self.subTest(world=world, goal=goal):
                pose = (0.0, 0.0, 0.0)
                follower = AvoidingFollower([goal])
                avoided = False
                for _ in range(600):
                    scan = zip((SCAN_MIN+i*SCAN_STEP for i in range(SCAN_COUNT)),
                               scan_ranges(*pose, WORLDS[world]))
                    v, w = follower.update_scan(*pose, scan)
                    avoided |= follower.following
                    self.assertLessEqual(abs(v), follower.MAX_LINEAR)
                    self.assertLessEqual(abs(w), follower.MAX_ANGULAR)
                    pose = integrate_pose(*pose, v, w, 0.1)
                    self.assertGreater(clearance(*pose[:2], WORLDS[world]), 0.04)
                    if follower.index:
                        break
                self.assertTrue(avoided)
                self.assertEqual(follower.index, 1)
                self.assertLessEqual(math.hypot(pose[0]-goal[0], pose[1]-goal[1]), 0.05)


if __name__ == '__main__':
    unittest.main()
