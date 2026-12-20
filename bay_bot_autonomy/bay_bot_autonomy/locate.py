"""
Correct the robot's position by matching the LiDAR scan to the known map.

Adding up the wheel and gyro movements drifts, by about half a metre after a long drive.
The arena is known from the assignment (walls, bay, nine grey cylinders), so the scan can
be laid over the map and the pose nudged to where the scan fits best. Everything here is in
the pad frame: x forward from the start pad, y to the left.
"""

import math

import numpy as np

# Inner faces of the arena walls (the walls are at 4 m from the centre, 0.1 m thick).
ARENA_X = (-1.35, 6.55)
ARENA_Y = (-3.95, 3.95)

# Wall segments of the bay as (x1, y1, x2, y2): inner faces, outer faces and the wall ends.
BAY = [
    (4.2, 0.5, 5.4, 0.5), (4.2, 0.6, 5.5, 0.6), (4.2, 0.5, 4.2, 0.6),
    (4.2, -0.5, 5.4, -0.5), (4.2, -0.6, 5.5, -0.6), (4.2, -0.5, 4.2, -0.6),
    (5.4, -0.5, 5.4, 0.5), (5.5, -0.6, 5.5, 0.6),
]

# The grey cylinders as (x, y, radius).
OBSTACLES = [
    (3.8, 1.5, 0.15), (1.1, -1.0, 0.25), (3.6, -1.8, 0.1),
    (1.8, 1.2, 0.175), (3.2, 2.6, 0.2), (0.1, 2.8, 0.125),
    (0.6, -2.5, 0.225), (-0.6, 0.5, 0.15), (4.1, -3.0, 0.175),
]

LIDAR_X = -0.09         # the LiDAR sits this far behind the middle of the robot
CELL = 0.04             # size of a cell of the distance map in metres
CAP = 0.3               # a scan point further than this from the map counts as 0.3 (an object)
GOOD_MATCH = 0.08       # accept a fix only if scan points are this close to the map on average
SURE_MATCH = 0.06       # a fix after getting lost must fit this well


def segment_distance(px, py, seg):
    """Distance from points to a line segment."""
    x1, y1, x2, y2 = seg
    dx, dy = x2 - x1, y2 - y1
    t = np.clip(((px - x1) * dx + (py - y1) * dy) / (dx * dx + dy * dy), 0.0, 1.0)
    return np.hypot(px - (x1 + t * dx), py - (y1 + t * dy))


def build_map():
    """Return the distance map (distance to the nearest wall or cylinder) and its corner."""
    xs = np.arange(ARENA_X[0] - 0.1, ARENA_X[1] + 0.1, CELL)
    ys = np.arange(ARENA_Y[0] - 0.1, ARENA_Y[1] + 0.1, CELL)
    px, py = np.meshgrid(xs, ys, indexing='ij')
    walls = list(BAY) + [
        (ARENA_X[0], ARENA_Y[0], ARENA_X[1], ARENA_Y[0]),
        (ARENA_X[0], ARENA_Y[1], ARENA_X[1], ARENA_Y[1]),
        (ARENA_X[0], ARENA_Y[0], ARENA_X[0], ARENA_Y[1]),
        (ARENA_X[1], ARENA_Y[0], ARENA_X[1], ARENA_Y[1])]
    distance = np.full(px.shape, 10.0)
    for seg in walls:
        distance = np.minimum(distance, segment_distance(px, py, seg))
    for cx, cy, radius in OBSTACLES:
        distance = np.minimum(distance, np.maximum(np.hypot(px - cx, py - cy) - radius, 0.0))
    return distance, (xs[0], ys[0])


def scan_points(ranges, angle_min, angle_increment, step=3):
    """Return the scan as points (x, y) in the LiDAR frame, dropping bad readings."""
    r = np.asarray(ranges, dtype=float)[::step]
    a = angle_min + angle_increment * np.arange(len(ranges))[::step]
    good = np.isfinite(r) & (r > 0.25) & (r < 7.5)
    x, y = r[good] * np.cos(a[good]), r[good] * np.sin(a[good])
    # the arms and the object being pushed are in front of the robot: they are not the map
    own = (x + LIDAR_X >= 0.0) & (x + LIDAR_X <= 0.7) & (np.abs(y) <= 0.45)
    return x[~own], y[~own]


class Locator:
    """Finds where the scan fits the map best, near a first guess of the pose."""

    def __init__(self):
        """Build the distance map once."""
        self.distance, self.corner = build_map()

    def cost(self, x, y, yaw, lx, ly):
        """Mean distance of the scan points to the map for each candidate pose (arrays)."""
        cos, sin = np.cos(yaw)[:, None], np.sin(yaw)[:, None]
        px = x[:, None] + LIDAR_X * cos + lx[None, :] * cos - ly[None, :] * sin
        py = y[:, None] + LIDAR_X * sin + lx[None, :] * sin + ly[None, :] * cos
        i = np.rint((px - self.corner[0]) / CELL).astype(int)
        j = np.rint((py - self.corner[1]) / CELL).astype(int)
        inside = (i >= 0) & (j >= 0) & (i < self.distance.shape[0]) & (j < self.distance.shape[1])
        d = np.where(inside, self.distance[np.clip(i, 0, self.distance.shape[0] - 1),
                                           np.clip(j, 0, self.distance.shape[1] - 1)], CAP)
        return np.minimum(d, CAP).mean(axis=1)

    def search(self, pose, lx, ly, span, step, turn, turn_step):
        """Try poses around the guess and return the best (x, y, yaw, cost)."""
        offsets = np.arange(-span, span + 1e-9, step)
        turns = np.arange(-turn, turn + 1e-9, turn_step)
        ox, oy, ot = np.meshgrid(offsets, offsets, turns, indexing='ij')
        x = pose[0] + ox.ravel()
        y = pose[1] + oy.ravel()
        yaw = pose[2] + ot.ravel()
        costs = self.cost(x, y, yaw, lx, ly)
        best = int(np.argmin(costs))
        return x[best], y[best], yaw[best], costs[best]

    def fix(self, pose, ranges, angle_min, angle_increment):
        """
        Return (x, y, yaw, cost) of the best fit near the pose, or None if nothing fits.

        A coarse search over 0.5 m and 14 degrees is followed by a fine search round the winner.
        """
        lx, ly = scan_points(ranges, angle_min, angle_increment)
        if len(lx) < 40:
            return None
        x, y, yaw, _ = self.search(pose, lx, ly, 0.5, 0.1, math.radians(14), math.radians(3))
        x, y, yaw, cost = self.search((x, y, yaw), lx, ly, 0.1, 0.02,
                                      math.radians(3), math.radians(0.75))
        if cost > GOOD_MATCH:
            return None
        return x, y, (yaw + math.pi) % (2 * math.pi) - math.pi, cost

    def relocate(self, pose, ranges, angle_min, angle_increment):
        """
        Find the pose again after getting lost: search 2.4 m and 60 degrees round the guess.

        Returns (x, y, yaw, cost) or None if no pose fits the scan well enough.
        """
        lx, ly = scan_points(ranges, angle_min, angle_increment)
        if len(lx) < 40:
            return None
        best = self.search(pose, lx, ly, 2.4, 0.2, math.radians(60), math.radians(10))
        best = self.search(best[:3], lx, ly, 0.25, 0.05, math.radians(10), math.radians(2))
        x, y, yaw, cost = self.search(best[:3], lx, ly, 0.06, 0.02,
                                      math.radians(2), math.radians(0.5))
        if cost > SURE_MATCH:
            return None
        return x, y, (yaw + math.pi) % (2 * math.pi) - math.pi, cost
