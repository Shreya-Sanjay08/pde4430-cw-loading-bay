"""
Plain geometry for the autonomy node. It has no ROS imports so it can be unit tested.

Poses are (x, y, yaw) in the "pad frame": the robot's odometry measured from where it started
on the start pad. In that frame x points toward the bay and y points to the robot's left.
"""

import heapq
import math

import numpy as np

# Camera: 320 pixels wide, 1.2 rad horizontal field of view, mounted 0.13 m ahead of the pose
IMAGE_WIDTH = 320
FIELD_OF_VIEW = 1.2
FOCAL_PX = (IMAGE_WIDTH / 2) / math.tan(FIELD_OF_VIEW / 2)
CAMERA_X = 0.13
CHASSIS_FRONT = 0.15    # front of the chassis ahead of the robot centre
ARM_ANGLE = math.radians(20)    # each deployed pusher arm is this far from straight ahead
ARM_HINGE_Y = 0.19      # the arm hinges are this far either side of the centre line
ROBOT_CLEAR = 0.4      # keep this far from obstacles so the arms do not catch on them


def wrap_angle(angle):
    """Return the angle in the range -pi to pi."""
    return math.atan2(math.sin(angle), math.cos(angle))


def clamp(value, low, high):
    """Return value limited to the range low..high."""
    return max(low, min(high, value))


def to_pad_frame(origin, pose):
    """Express an odometry pose relative to the first pose seen (the start pad)."""
    ox, oy, oyaw = origin
    dx, dy = pose[0] - ox, pose[1] - oy
    return (math.cos(oyaw) * dx + math.sin(oyaw) * dy,
            -math.sin(oyaw) * dx + math.cos(oyaw) * dy,
            wrap_angle(pose[2] - oyaw))


def advance(pose, distance, heading):
    """Move a pose forward by a distance along the given heading and keep that heading."""
    return (pose[0] + distance * math.cos(heading),
            pose[1] + distance * math.sin(heading),
            heading)


def blob_bearing(centre_px):
    """Angle to a blob seen at this image column, positive to the left."""
    return math.atan2(IMAGE_WIDTH / 2 - centre_px, FOCAL_PX)


def blob_range(width_px, diameter, bearing=0.0):
    """
    Distance from the camera to an object of known diameter that is width_px wide.

    The apparent width gives the depth along the camera axis. Dividing by cos(bearing) turns
    that into the distance along the line of sight to an object that is off to the side.
    """
    return FOCAL_PX * diameter / max(width_px, 1.0) / math.cos(bearing)


def object_position(pose, bearing, distance):
    """Position (x, y) of an object seen from the camera at the given bearing and distance."""
    x, y, yaw = pose
    camera_x = x + CAMERA_X * math.cos(yaw)
    camera_y = y + CAMERA_X * math.sin(yaw)
    angle = yaw + bearing
    return (camera_x + distance * math.cos(angle), camera_y + distance * math.sin(angle))


def push_point(obj, goal, radius, gap):
    """Point behind the object, on the line from the goal through it, and the push heading."""
    dx, dy = goal[0] - obj[0], goal[1] - obj[1]
    length = math.hypot(dx, dy)
    ux, uy = dx / length, dy / length
    behind = radius + gap
    return (obj[0] - ux * behind, obj[1] - uy * behind), math.atan2(dy, dx)


def carried_point(pose, radius):
    """Where an object of this radius sits when it is carried between the pusher arms."""
    wedged = (radius - ARM_HINGE_Y * math.cos(ARM_ANGLE)) / math.sin(ARM_ANGLE)
    ahead = CHASSIS_FRONT + max(radius, wedged)
    return (pose[0] + ahead * math.cos(pose[2]), pose[1] + ahead * math.sin(pose[2]))


def path_target(path, point, lookahead):
    """Return the point on the path lookahead metres beyond the point nearest to `point`."""
    best = None
    for i in range(len(path) - 1):
        ax, ay = path[i]
        dx, dy = path[i + 1][0] - ax, path[i + 1][1] - ay
        seg_sq = dx * dx + dy * dy
        t = 0.0
        if seg_sq > 1e-9:
            t = clamp(((point[0] - ax) * dx + (point[1] - ay) * dy) / seg_sq, 0.0, 1.0)
        distance = math.hypot(point[0] - (ax + t * dx), point[1] - (ay + t * dy))
        if best is None or distance < best[0] - 1e-9:
            best = (distance, i, t)
    _, i, t = best
    position = t * math.hypot(path[i + 1][0] - path[i][0], path[i + 1][1] - path[i][1]) + lookahead
    while True:
        ax, ay = path[i]
        bx, by = path[i + 1]
        length = math.hypot(bx - ax, by - ay)
        if i == len(path) - 2 or position <= length:
            f = 1.0 if length < 1e-9 else min(position / length, 1.0)
            return (ax + f * (bx - ax), ay + f * (by - ay))
        position -= length
        i += 1


def reached_end(path, point, tolerance):
    """Return True if point is near the end of the path, or has gone past it on the last leg."""
    end = path[-1]
    if math.hypot(end[0] - point[0], end[1] - point[1]) <= tolerance:
        return True
    ax, ay = path[-2]
    dx, dy = end[0] - ax, end[1] - ay
    length = math.hypot(dx, dy)
    if length < 1e-9:
        return False
    along = ((point[0] - end[0]) * dx + (point[1] - end[1]) * dy) / length
    across = abs((point[0] - ax) * dy - (point[1] - ay) * dx) / length
    return along >= -0.05 and across <= 0.5


def segment_gap(point, a, b):
    """Distance from a point to the segment a-b."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    length_sq = dx * dx + dy * dy
    t = 0.0
    if length_sq > 1e-9:
        t = clamp(((point[0] - a[0]) * dx + (point[1] - a[1]) * dy) / length_sq, 0.0, 1.0)
    return math.hypot(point[0] - a[0] - t * dx, point[1] - a[1] - t * dy)


def path_is_clear(path, obstacles, radius, margin):
    """Return True if an object of this radius pushed along the path misses every obstacle."""
    for ox, oy, size in obstacles:
        for i in range(len(path) - 1):
            if segment_gap((ox, oy), path[i], path[i + 1]) < size + radius + margin:
                return False
    return True


def turn_between(a, b, c):
    """Return the change of direction in radians when going from a to b to c."""
    first = math.atan2(b[1] - a[1], b[0] - a[0])
    second = math.atan2(c[1] - b[1], c[0] - b[0])
    return abs(wrap_angle(second - first))


def push_path(start, waypoint, goal, radius, obstacles):
    """
    Return the path to push an object along: start, (a detour point,) waypoint, goal.

    The direct path is used when it misses the obstacles. Otherwise the shortest path through
    one extra point that misses them by a safe margin is used.
    """
    direct = [start, waypoint, goal]
    margin = max(0.1, ROBOT_CLEAR - radius)     # the robot and its arms follow the same path
    if (path_is_clear(direct, obstacles, radius, margin)
            and turn_between(start, waypoint, goal) <= math.radians(80)):
        return direct
    best, best_length = direct, None
    for gx in range(-8, 40):
        for gy in range(-34, 35):
            via = (gx * 0.15, gy * 0.1)
            path = [start, via, waypoint, goal]
            turns = (turn_between(start, via, waypoint), turn_between(via, waypoint, goal))
            if turns[0] > math.radians(70) or turns[1] > math.radians(80):
                continue
            if not path_is_clear(path, obstacles, radius, margin):
                continue
            length = sum(math.hypot(path[i + 1][0] - path[i][0], path[i + 1][1] - path[i][1])
                         for i in range(3))
            if best_length is None or length < best_length:
                best, best_length = path, length
    if best_length is None:
        return two_bend_path(start, waypoint, goal, radius, obstacles, margin) or best
    return best


def two_bend_path(start, waypoint, goal, radius, obstacles, margin, step=0.3):
    """
    Return start, a, b, waypoint, goal with no sharp turn and room for the robot, or None.

    Used when the object has to be turned round a long way (for example from beside the bay)
    and one extra point is not enough. Tries every pair of points on a coarse grid.
    """
    xs = np.arange(-0.7, 6.0, step)
    ys = np.arange(-3.3, 3.4, step)
    points = np.array([(x, y) for x in xs for y in ys])
    keep = np.ones(len(points), dtype=bool)
    for ox, oy, size in obstacles:
        keep &= np.hypot(points[:, 0] - ox, points[:, 1] - oy) > size + radius + margin
    points = points[keep]

    def gaps(a, b):
        """Smallest distance from any obstacle edge to the segments a[i] -> b[j]."""
        ab = b[None, :, :] - a[:, None, :]
        length_sq = np.maximum((ab ** 2).sum(axis=2), 1e-9)
        worst = np.full(length_sq.shape, 9.0)
        for ox, oy, size in obstacles:
            rel = np.array([ox, oy])[None, None, :] - a[:, None, :]
            t = np.clip((rel * ab).sum(axis=2) / length_sq, 0.0, 1.0)
            near = rel - t[:, :, None] * ab
            worst = np.minimum(worst, np.hypot(near[:, :, 0], near[:, :, 1]) - size - radius)
        return worst

    def heading(a, b):
        return np.arctan2(b[..., 1] - a[..., 1], b[..., 0] - a[..., 0])

    def turn(a, b):
        return np.abs(np.arctan2(np.sin(b - a), np.cos(b - a)))

    here = np.array(start)[None, :]
    wp = np.array(waypoint)[None, :]
    first = heading(here, points)                       # start -> a
    last = heading(points, wp)                          # b -> waypoint
    final = math.atan2(goal[1] - waypoint[1], goal[0] - waypoint[0])
    middle = heading(points[:, None, :], points[None, :, :])      # a -> b
    limit = math.radians(70)
    ok = (turn(first[:, None], middle) <= limit) & (turn(middle, last[None, :]) <= limit)
    ok &= (turn(last, final) <= math.radians(80))[None, :]
    ok &= gaps(points, points) > margin
    ok &= (gaps(here, points)[0] > margin)[:, None]
    ok &= (gaps(points, wp)[:, 0] > margin)[None, :]
    spread = np.hypot(points[:, None, 0] - points[None, :, 0],
                      points[:, None, 1] - points[None, :, 1])
    ok &= spread > 0.6
    if not ok.any():
        return None
    length = (np.hypot(points[:, 0] - start[0], points[:, 1] - start[1])[:, None] + spread
              + np.hypot(points[:, 0] - waypoint[0], points[:, 1] - waypoint[1])[None, :])
    length = np.where(ok, length, 1e9)
    i, j = np.unravel_index(np.argmin(length), length.shape)
    return [start, tuple(points[i]), tuple(points[j]), waypoint, goal]


def staging_is_clear(point, obstacles, room=0.6, walls=((-1.35, 6.55), (-3.95, 3.95))):
    """Return True if the robot can turn on the spot here, arms open, without hitting anything."""
    for ox, oy, size in obstacles:
        if math.hypot(point[0] - ox, point[1] - oy) < size + room:
            return False
    (x_low, x_high), (y_low, y_high) = walls
    side = room - 0.15      # a wall can be closer than an obstacle: it does not stick out
    return (x_low + side <= point[0] <= x_high - side
            and y_low + side <= point[1] <= y_high - side)


def stage_path(start, waypoint, goal, radius, obstacles, gap):
    """
    Return the path to push along, chosen so the spot behind the object is free.

    The usual path is used when the robot has room to line up behind the object. If not, the
    object is first pushed a short way in another direction, to a point that does leave room.
    """
    path = push_path(start, waypoint, goal, radius, obstacles)
    behind, _ = push_point(start, path[1], radius, gap)
    if staging_is_clear(behind, obstacles):
        return path
    heading = math.atan2(path[1][1] - start[1], path[1][0] - start[0])
    for degrees in (20, -20, 40, -40, 60, -60, 80, -80, 100, -100):
        angle = heading + math.radians(degrees)
        via = (start[0] + 0.7 * math.cos(angle), start[1] + 0.7 * math.sin(angle))
        behind, _ = push_point(start, via, radius, gap)
        if not staging_is_clear(behind, obstacles) or not staging_is_clear(via, obstacles, 0.3):
            continue
        rest = push_path(via, waypoint, goal, radius, obstacles)
        if turn_between(start, via, rest[1]) > math.radians(80):
            continue
        if path_is_clear([start, via] + rest[1:], obstacles, radius,
                         max(0.1, ROBOT_CLEAR - radius)):
            return [start, via] + rest[1:]
    return path


def soften_corners(path, obstacles, radius, cut=0.35, limit=math.radians(50)):
    """
    Replace every sharp bend in a push path with two gentler ones.

    An object with no friction slides out from between the arms when the robot turns hard, so
    a corner P is cut: the path leaves the leg a little before P and joins the next leg a little
    after it. If that cut would touch an obstacle, the path is left as it was.
    """
    softer = [path[0]]
    for p, b in zip(path[1:], path[2:]):
        a = softer[-1]
        if turn_between(a, p, b) <= limit:
            softer.append(p)
            continue
        before, after = math.hypot(p[0] - a[0], p[1] - a[1]), math.hypot(b[0] - p[0], b[1] - p[1])
        d1, d2 = min(cut, 0.4 * before), min(cut, 0.4 * after)
        softer.append((p[0] + (a[0] - p[0]) * d1 / before, p[1] + (a[1] - p[1]) * d1 / before))
        softer.append((p[0] + (b[0] - p[0]) * d2 / after, p[1] + (b[1] - p[1]) * d2 / after))
    softer.append(path[-1])
    if path_is_clear(softer, obstacles, radius, max(0.1, ROBOT_CLEAR - radius - 0.1)):
        return softer
    return list(path)


def free_cells(obstacles, extra, clear, step=0.1):
    """
    Return a grid of the arena, True where the robot's middle may go.

    Cells closer than clear to a wall, an obstacle, the bay walls or an extra (x, y, size)
    circle are blocked. Cell (i, j) is at x = -1.35 + i * step, y = -3.95 + j * step.
    """
    xs = -1.35 + step * np.arange(int(round(7.9 / step)) + 1)
    ys = -3.95 + step * np.arange(int(round(7.9 / step)) + 1)
    grid_x, grid_y = np.meshgrid(xs, ys, indexing='ij')
    free = ((grid_x >= -1.35 + clear) & (grid_x <= 6.55 - clear)
            & (grid_y >= -3.95 + clear) & (grid_y <= 3.95 - clear))
    for ox, oy, size in list(obstacles) + list(extra):
        free &= np.hypot(grid_x - ox, grid_y - oy) >= size + clear
    in_bay = (grid_x >= 4.2 - clear) & (np.abs(grid_y) <= 0.6 + clear)
    return free & ~in_bay


def plan_route(start, goal, obstacles, extra=(), clear=0.45, step=0.1):
    """
    Return the points to drive through to get from start to goal round the obstacles.

    This is A* over a grid of the arena, then the route is straightened wherever a straight
    line is clear. Returns None if there is no way through.
    """
    free = free_cells(obstacles, extra, clear, step)
    size = free.shape[0]

    def cell(point):
        return (int(clamp(round((point[0] + 1.35) / step), 0, size - 1)),
                int(clamp(round((point[1] + 3.95) / step), 0, size - 1)))

    def point_of(index):
        return (-1.35 + index[0] * step, -3.95 + index[1] * step)

    first, last = cell(start), cell(goal)
    reach = int(0.35 / step)        # the robot is already here, so its surroundings are allowed
    free[max(0, first[0] - reach):first[0] + reach + 1,
         max(0, first[1] - reach):first[1] + reach + 1] = True
    if not free[last]:
        return None
    best = {first: 0.0}
    came = {}
    queue = [(0.0, first)]
    while queue:
        _, here = heapq.heappop(queue)
        if here == last:
            break
        for di in (-1, 0, 1):
            for dj in (-1, 0, 1):
                there = (here[0] + di, here[1] + dj)
                if (di == 0 and dj == 0) or not (0 <= there[0] < size and 0 <= there[1] < size):
                    continue
                if not free[there]:
                    continue
                cost = best[here] + (1.414 if di and dj else 1.0)
                if cost < best.get(there, 1e9):
                    best[there] = cost
                    came[there] = here
                    remaining = math.hypot(last[0] - there[0], last[1] - there[1])
                    heapq.heappush(queue, (cost + remaining, there))
    if last not in came and last != first:
        return None
    cells = [last]
    while cells[-1] != first:
        cells.append(came[cells[-1]])
    cells.reverse()

    def line_is_free(a, b):
        length = math.hypot(b[0] - a[0], b[1] - a[1])
        for k in range(int(length / (step / 2)) + 1):
            t = k * (step / 2) / length if length > 0 else 0.0
            if not free[cell((a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])))]:
                return False
        return True

    route, anchor, index = [], point_of(first), 0
    while index < len(cells) - 1:
        reachable = index + 1
        for later in range(len(cells) - 1, index, -1):
            if line_is_free(anchor, point_of(cells[later])):
                reachable = later
                break
        index = reachable
        anchor = point_of(cells[index])
        route.append(anchor)
    if not route:       # already standing in the goal's grid cell
        return [(goal[0], goal[1])]
    route[-1] = (goal[0], goal[1])
    return route


def detour(start, target, obstacle, keep):
    """
    Return the points to drive through to get from start to target.

    If the straight path passes closer than keep to the obstacle, one extra point is added
    beside the obstacle so the robot goes round it.
    """
    sx, sy = start
    dx, dy = target[0] - sx, target[1] - sy
    length_sq = dx * dx + dy * dy
    if length_sq < 1e-9:
        return [target]
    t = clamp(((obstacle[0] - sx) * dx + (obstacle[1] - sy) * dy) / length_sq, 0.0, 1.0)
    nearest = (sx + t * dx, sy + t * dy)
    vx, vy = nearest[0] - obstacle[0], nearest[1] - obstacle[1]
    gap = math.hypot(vx, vy)
    if gap >= keep:
        return [target]
    if gap < 1e-6:  # path goes straight through the centre: pass on the left
        length = math.sqrt(length_sq)
        vx, vy, gap = -dy / length, dx / length, 1.0
    scale = keep * 1.2 / gap
    return [(obstacle[0] + vx * scale, obstacle[1] + vy * scale), target]


def drive_command(pose, target, max_speed):
    """Return (linear, angular, distance) to drive toward a target point."""
    dx, dy = target[0] - pose[0], target[1] - pose[1]
    distance = math.hypot(dx, dy)
    error = wrap_angle(math.atan2(dy, dx) - pose[2])
    if abs(error) > 0.6:
        return 0.0, clamp(1.5 * error, -0.8, 0.8), distance   # turn first
    linear = clamp(distance, 0.05, max_speed)
    return linear, clamp(2.0 * error, -0.8, 0.8), distance


def turn_command(pose, heading):
    """Return (angular, error) to turn in place toward a heading."""
    error = wrap_angle(heading - pose[2])
    angular = clamp(1.5 * error, -0.6, 0.6)
    if abs(error) > 0.03 and abs(angular) < 0.12:
        angular = math.copysign(0.12, error)   # do not stall near the target heading
    return angular, error


def sector_ranges(ranges, angle_min, angle_increment, low, high, range_max):
    """Ranges between two angles. Misses count as range_max."""
    found = []
    for index, distance in enumerate(ranges):
        angle = angle_min + index * angle_increment
        if low <= angle <= high:
            found.append(distance if math.isfinite(distance) else range_max)
    return found


def avoid_turn(ranges, angle_min, angle_increment, range_max, stop_distance):
    """
    Return the angular speed to turn away from something ahead, or None if the way is clear.

    "Ahead" is a strip in front of the LiDAR as wide as the robot plus a margin, so an obstacle
    that would scrape the side of the robot also counts. Turns toward the side with more room.
    """
    blocked = False
    for index, distance in enumerate(ranges):
        if not math.isfinite(distance):
            continue
        angle = angle_min + index * angle_increment
        ahead, sideways = distance * math.cos(angle), distance * math.sin(angle)
        if 0.0 < ahead < stop_distance and abs(sideways) < 0.38:
            blocked = True
            break
    if not blocked:
        return None
    left = sector_ranges(ranges, angle_min, angle_increment, 0.3, 1.6, range_max)
    right = sector_ranges(ranges, angle_min, angle_increment, -1.6, -0.3, range_max)
    left_free = sum(left) / len(left) if left else 0.0
    right_free = sum(right) / len(right) if right else 0.0
    return 0.6 if left_free >= right_free else -0.6
