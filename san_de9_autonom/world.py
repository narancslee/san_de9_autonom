"""Circular test obstacles and an ideal planar range sensor."""

import math

ROBOT_RADIUS = 0.18
SCAN_COUNT = 180
SCAN_MIN = -math.pi
SCAN_STEP = 2 * math.pi / SCAN_COUNT
SCAN_MAX_RANGE = 6.0

WORLDS = {
    'clear': (),
    'single': ((1.2, 0.0, 0.30),),
    'double': ((1.2, 0.0, 0.30), (2.45, 0.20, 0.30)),
    'offset': ((1.4, -0.22, 0.40),),
    'slalom': ((1.1, 0.22, 0.28), (2.15, -0.30, 0.32),
               (3.15, 0.25, 0.35)),
    'gap': ((1.6, -0.78, 0.42), (1.6, 0.78, 0.42)),
    'cluster': ((1.5, 0.0, 0.42), (2.12, -0.42, 0.40),
                (2.1, 0.43, 0.38)),
    'blocked_goal': ((2.6, 0.0, 0.35),),
}


def clearance(x, y, obstacles):
    """Distance from the circular robot footprint to the closest obstacle."""
    return min((math.hypot(x-cx, y-cy)-r-ROBOT_RADIUS
                for cx, cy, r in obstacles), default=math.inf)


def scan_ranges(x, y, yaw, obstacles):
    """Return one range in metres per robot-relative laser bearing.

    Intersect rays from the world pose (x, y, yaw) with circles (cx, cy, r).
    Positive infinity denotes no detected surface within the sensor range.
    """
    result = []
    for i in range(SCAN_COUNT):
        angle = yaw + SCAN_MIN + i * SCAN_STEP
        ux, uy = math.cos(angle), math.sin(angle)
        nearest = math.inf
        for cx, cy, radius in obstacles:
            dx, dy = cx-x, cy-y
            projection = dx*ux + dy*uy
            discriminant = radius*radius - (dx*dx + dy*dy - projection*projection)
            if discriminant >= 0:
                hit = projection - math.sqrt(discriminant)
                if 0 <= hit <= SCAN_MAX_RANGE:
                    nearest = min(nearest, hit)
        result.append(nearest)
    return result


def motion_blocked(x, y, velocity, dt, obstacles):
    """Return whether translation could exhaust the available clearance.

    The bound compares clearance in metres with abs(velocity) * dt plus
    a 5 mm margin; it is conservative and independent of steering angle.
    """
    return (abs(velocity) > 0.0 and
            clearance(x, y, obstacles) <= abs(velocity)*dt + 0.005)
