import math
import unittest

from experiments.compare import simulate
from san_de9_autonom.sector_navigation import SectorFollower
from san_de9_autonom.world import motion_blocked, WORLDS


class SectorTest(unittest.TestCase):
    def test_candidate_capsule(self):
        self.assertFalse(SectorFollower.free_direction(0, 1, [(0.5, 0.2)], 0.32))
        self.assertTrue(SectorFollower.free_direction(math.pi/2, 1, [(0.5, 0)], 0.32))
        self.assertFalse(SectorFollower.free_direction(0, 1, [(1.2, 0)], 0.32))

    def test_stop_when_all_directions_blocked(self):
        follower = SectorFollower([(3, 0)])
        scan = [(i*math.pi/4, 0.2) for i in range(8)]
        self.assertEqual(follower.update_scan(0, 0, 0, scan), (0, 0))
        self.assertTrue(follower.following)

    def test_sector_reaches_without_guard(self):
        for world, target in [('single', (2.6, 0)), ('slalom', (4.3, 0))]:
            with self.subTest(world=world):
                result, _ = simulate(world, target, 'sector')
                self.assertEqual(result['status'], 'reached')
                self.assertEqual(result['guard_ticks'], 0)
                self.assertGreater(float(result['min_clearance_m']), 0.04)
                self.assertLessEqual(float(result['final_error_m']), 0.05)

    def test_timeout_not_success(self):
        result, _ = simulate('blocked_goal', (2.6, 0), 'sector', max_steps=50)
        self.assertEqual(result['status'], 'timeout')

    def test_guard_shared(self):
        self.assertFalse(motion_blocked(0, 0, 1, 0.1, WORLDS['single']))
        self.assertTrue(motion_blocked(0.7, 0, 1, 0.1, WORLDS['single']))
        self.assertFalse(motion_blocked(0.7, 0, 0, 0.1, WORLDS['single']))
