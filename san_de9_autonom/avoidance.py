"""Reactive contour following using only range measurements and odometry."""

import math

from san_de9_autonom.navigation import WaypointFollower, wrap_angle


class AvoidingFollower(WaypointFollower):
    """Follow a goal directly or trace an obstacle until the goal ray is clear."""

    CORRIDOR = 0.32
    LOOKAHEAD = 1.1
    STANDOFF = 0.43
    FOLLOW_SPEED = 0.45

    def __init__(self, points):
        super().__init__(points)
        self.following = False
        self.hit_distance = 0.0

    @staticmethod
    def blocked(points, heading, distance):
        """Check finite range hits inside the forward goal-aligned corridor."""
        for angle, r in points:
            delta = wrap_angle(angle-heading)
            along = r*math.cos(delta)
            cross = abs(r*math.sin(delta))
            if 0 < along < min(distance, AvoidingFollower.LOOKAHEAD) and cross < AvoidingFollower.CORRIDOR:
                return True
        return False

    def update_scan(self, x, y, yaw, scan):
        """Return velocity commands from the world pose and polar scan.

        The scan consists of robot-relative bearings in radians and ranges
        in metres. Remember the goal distance when the corridor first becomes blocked
        to decide when goal tracking can resume.
        """
        before = self.index
        v, w = super().update(x, y, yaw)
        if self.index != before:
            self.following = False
        if self.index == len(self.points):
            return 0.0, 0.0
        gx, gy = self.points[self.index]
        dist = math.hypot(gx-x, gy-y)
        goal_heading = wrap_angle(math.atan2(gy-y, gx-x)-yaw)
        hits = [(a, r) for a, r in scan if math.isfinite(r) and r >= 0]
        blocked = self.blocked(hits, goal_heading, dist)
        if self.following and (not hits or
                (not blocked and dist < self.hit_distance-0.10)):
            self.following = False
        if not self.following and blocked:
            self.following = True
            self.hit_distance = dist
        if not self.following:
            return v, w

        # Keep the obstacle to the right, with a radial correction
        # around the desired sensor-to-surface distance.
        bearing, nearest = min(hits, key=lambda pair: pair[1])
        correction = max(-0.75, min(0.75, 2.5*(self.STANDOFF-nearest)))
        desired = wrap_angle(bearing + math.pi/2 + correction)
        angular = max(-self.MAX_ANGULAR, min(self.MAX_ANGULAR, 2.0*desired))
        linear = self.FOLLOW_SPEED*max(0.0, math.cos(desired))
        if abs(desired) > math.pi/4:
            linear = 0.0
        return linear, angular
