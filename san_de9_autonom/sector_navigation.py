"""Local free-heading selection from an instantaneous planar range scan."""

import math

from san_de9_autonom.navigation import WaypointFollower, wrap_angle


class SectorFollower(WaypointFollower):
    """Select a safe heading by evaluating discrete polar sectors.

    Unlike a full VFH implementation, this controller uses no occupancy
    grid, histogram accumulation or global map.
    """

    LOOKAHEAD = 1.05
    MARGIN = 0.32
    SECTOR_COUNT = 72

    def __init__(self, points):
        super().__init__(points)
        self.following = False
        self.previous_heading = None

    @staticmethod
    def free_direction(angle, length, hits, margin):
        """Check a robot-relative segment against Cartesian laser hits.

        Length and margin are in metres. Reject a hit if its distance to
        the nearest point of the finite segment is smaller than margin.
        """
        ux, uy = math.cos(angle), math.sin(angle)
        for px, py in hits:
            along = max(0.0, min(length, px*ux + py*uy))
            if (px-along*ux)**2 + (py-along*uy)**2 < margin**2:
                return False
        return True

    def update_scan(self, x, y, yaw, scan):
        """Return linear and angular commands for the lowest-cost free heading.

        Convert polar scan hits to robot-frame Cartesian coordinates and
        retain the chosen world-frame heading to discourage oscillation.
        """
        before = self.index
        v, w = super().update(x, y, yaw)
        if self.index != before:
            self.previous_heading = None
        if self.index == len(self.points):
            self.following = False
            return 0.0, 0.0

        gx, gy = self.points[self.index]
        dist = math.hypot(gx-x, gy-y)
        target = math.atan2(gy-y, gx-x)
        goal = wrap_angle(target-yaw)
        hits = [(r*math.cos(a), r*math.sin(a)) for a,r in scan
                if math.isfinite(r) and 0 <= r <= self.LOOKAHEAD+self.MARGIN]
        length = min(dist, self.LOOKAHEAD)
        direct = self.free_direction(goal, length, hits, self.MARGIN)
        if direct:
            selected = goal
            self.following = False
        else:
            self.following = True
            candidates = [wrap_angle(goal+i*2*math.pi/self.SECTOR_COUNT)
                          for i in range(self.SECTOR_COUNT)]
            free = [a for a in candidates
                    if self.free_direction(a, length, hits, self.MARGIN)]
            if not free:
                self.previous_heading = None
                return 0.0, 0.0

            def cost(a):
                change = 0.0 if self.previous_heading is None else abs(
                    wrap_angle(yaw+a-self.previous_heading))
                return abs(wrap_angle(a-goal)) + 0.25*abs(a) + 0.35*change

            selected = min(free, key=cost)
        self.previous_heading = wrap_angle(yaw+selected)
        angular = max(-self.MAX_ANGULAR, min(self.MAX_ANGULAR, 2.0*selected))
        linear = min(self.MAX_LINEAR, 0.8*dist)*max(0.0, math.cos(selected))
        if self.following:
            linear = min(linear, 0.55)
        # A selected heading is not yet the robot's actual motion heading.
        # Rotate before moving unless the current forward segment is safe.
        if abs(selected)>math.pi/4 or not self.free_direction(
                0.0, min(length, 0.35), hits, self.MARGIN):
            linear = 0.0
        return linear, angular
