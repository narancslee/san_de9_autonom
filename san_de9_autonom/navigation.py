"""Planar kinematics and waypoint feedback control."""

import math


def wrap_angle(angle):
    """Normalize an angle in radians to the principal interval [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def parse_waypoints(text):
    """Return finite (x, y) waypoint tuples in metres from x,y;x,y text."""
    points = []
    for item in text.split(';'):
        parts = item.split(',')
        if len(parts) != 2:
            raise ValueError('Waypoints must use x,y;x,y format')
        x, y = map(float, parts)
        if not (math.isfinite(x) and math.isfinite(y)):
            raise ValueError('Waypoint coordinates must be finite')
        points.append((x, y))
    return points


def integrate_pose(x, y, yaw, linear, angular, dt):
    """Return the new (x, y, yaw) under constant linear and angular velocity.

    Position is in metres, yaw in radians and dt in seconds. The midpoint
    heading and sinc factor integrate the circular arc, including the
    straight-line limit when angular velocity is zero.
    """
    half_turn = angular * dt / 2.0
    distance = linear * dt
    if half_turn != 0.0:
        distance *= math.sin(half_turn) / half_turn
    return (x + distance * math.cos(yaw + half_turn),
            y + distance * math.sin(yaw + half_turn),
            wrap_angle(yaw + 2.0 * half_turn))


class WaypointFollower:
    """Visit waypoints in order using proportional position and heading control."""

    TOLERANCE = 0.05
    MAX_LINEAR = 1.0
    MAX_ANGULAR = 1.5

    def __init__(self, points):
        if not points or not all(math.isfinite(v) for p in points for v in p):
            raise ValueError('At least one finite waypoint is required')
        self.points = points
        self.index = 0

    def update(self, x, y, yaw):
        """Return (linear m/s, angular rad/s) for the supplied world pose.

        Advance past waypoints within the position tolerance; return zero
        velocities after the last waypoint.
        """
        while self.index < len(self.points):
            gx, gy = self.points[self.index]
            dx, dy = gx - x, gy - y
            distance = math.hypot(dx, dy)
            if distance <= self.TOLERANCE:
                self.index += 1
                continue
            heading_error = wrap_angle(math.atan2(dy, dx) - yaw)
            angular = max(-self.MAX_ANGULAR,
                          min(self.MAX_ANGULAR, 2.0 * heading_error))
            # Turn on the spot for large heading errors; otherwise slow
            # down until the heading is aligned with the next waypoint.
            linear = (min(self.MAX_LINEAR, 0.8 * distance)
                      * max(0.0, math.cos(heading_error)))
            if abs(heading_error) > math.pi / 4:
                linear = 0.0
            return linear, angular
        return 0.0, 0.0
