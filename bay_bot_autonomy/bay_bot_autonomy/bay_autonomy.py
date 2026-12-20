"""
Deliver the three objects into the bay without a human driving.

For each object in turn the node
  1. SEARCH: spins until the camera sees the object's colour,
  2. MEASURE: stands still and works out where the object is (bearing from the image column,
     distance from the apparent width, position from the odometry),
  3. TRAVEL: drives to a point behind the object, going round it and avoiding obstacles seen
     by the LiDAR,
  4. ALIGN and PUSH: faces the goal and pushes the object toward it,
  5. REVERSE: backs away. Objects far from the bay are pushed first to a point in front of
     the opening, then measured again and pushed in.

Only the camera, the LiDAR, the odometry and the IMU are used. Positions are in the pad frame
(measured from the start pad, heading from the gyro), where the bay is a fixed 4.2 m ahead of
the start.
Start this node with the robot on the start pad.
"""

import math

from bay_bot_autonomy import locate
from bay_bot_autonomy import navigation as nav
from bay_bot_autonomy import vision
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import Image, Imu, LaserScan
from std_msgs.msg import Float64

STEP = 0.1              # seconds between decisions
SEARCH_SPEED = 0.5      # rad/s while spinning to look for an object
TRAVEL_SPEED = 0.2      # m/s
PUSH_SPEED = 0.15       # m/s
REVERSE_SPEED = 0.2     # m/s
STAGE_GAP = 0.65        # robot stops this far from the object surface before pushing
LOOKAHEAD = 0.7         # the pushed object is steered toward the path this far ahead
ARM_TIME = 6.0          # seconds to let the arms finish swinging
FOLD_ANGLE = math.pi    # arms folded back along the sides
FIX_INTERVAL = 1.0       # seconds between corrections of the pose from the LiDAR
MAX_TRIES = 4           # shots at one object before giving up
SETTLE_TIME = 6.0       # seconds to wait at the end of a push before reversing
GOAL_TOLERANCE = 0.15   # the push ends when the pushed object is this close to the goal
AVOID_DISTANCE = 0.9    # an obstacle this close ahead of the LiDAR makes the robot turn away
TRAVEL_AVOID = 0.25     # on a planned route only something this close makes the robot swerve
FAR = 2.4              # objects further than this are measured again from closer
KEEP_OUT = 0.9          # keep this far from the target object when driving round it

# Bay in the pad frame: the opening is 4.2 m ahead of the start, the bay is 1.0 m wide.
WAYPOINT_X = 3.3        # waypoint 0.9 m in front of the opening
RELEASE_X = 4.2         # a sphere pushed this far is let go: it rolls on into the bay
SLOW_X = 3.6            # a sphere past this point is pushed slowly, so it reaches the wall gently
SLOW_PUSH = 0.06        # m/s
APPROACH_SPEED = 0.05   # m/s: creep up to the object, so that it is not knocked away
RAMP = 0.03             # m/s each second: speed up gently once the object is touched
CATCH_UP = 0.3          # extra m/s for each metre the object has rolled ahead of the arms
MAX_PUSH = 0.22         # m/s: the top speed when catching the object up

# name, camera colour, diameter, radius, goal (x, y) of the object centre in the bay.
# The large sphere goes to the back wall first; the small objects then fit beside it, just
# inside the opening.
TARGETS = [
    ('large_sphere', 'blue', 0.6, 0.3, (5.0, 0.0)),
    ('cylinder', 'green', 0.2, 0.1, (4.5, 0.2)),
    ('small_sphere', 'red', 0.2, 0.1, (4.5, -0.2)),
]


class BayAutonomy(Node):
    """State machine that finds, approaches and pushes each object into the bay."""

    def __init__(self):
        super().__init__(
            'bay_autonomy', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.pose = None        # (x, y, heading) in the pad frame, from the odometry and the gyro
        self.heading = None     # gyro heading, added up from the turning rate
        self.imu_time = None
        self.last_odom = None
        self.scan = None
        self.rgb = None
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(Imu, '/imu', self.on_imu, 50)
        self.create_subscription(LaserScan, '/scan', self.on_scan, 10)
        self.create_subscription(Image, '/camera/image_raw', self.on_image, 10)
        self.publisher = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.locator = locate.Locator()  # matches the LiDAR scan to the known map
        self.last_fix = 0.0
        self.last_turn = 0.0
        self.arm_angle = FOLD_ANGLE     # where the arms are told to be
        self.arms_since = 0.0           # when they were last told to move
        self.left_arm = self.create_publisher(Float64, '/left_arm_cmd', 10)
        self.right_arm = self.create_publisher(Float64, '/right_arm_cmd', 10)

        # Which objects to deliver, in order. Example: -p objects:="['large_sphere']"
        self.declare_parameter('objects', [t[0] for t in TARGETS])
        wanted = list(self.get_parameter('objects').value)
        self.remaining = [t for name in wanted for t in TARGETS if t[0] == name]
        self.rechecked = False  # set once every object has been looked at again at the end
        self.everything = list(self.remaining)
        self.target = None
        self.path = []          # route the object is pushed along: start, waypoint, goal
        self.tries = {}         # how many times each object has been pushed
        self.sighting = None    # the direction the object was last seen in
        self.bad_fixes = 3      # position fixes in a row that failed: 3 means lost
        self.good_fix_at = -100.0   # when the position was last confirmed by the LiDAR
        self.last_report = 0.0
        self.obj = None         # latest estimate of the object position
        self.route = []
        self.samples = []
        self.lost = 0
        self.spun = 0.0
        self.searches = 0
        self.last_yaw = None
        self.avoid_until = 0.0
        self.travel_logged = -100.0
        self.push_heading = 0.0
        self.debug_count = 0
        self.after_travel = 'ALIGN'
        self.progress = None    # (pose, time) used to notice that the robot is stuck
        self.reverse_from = None
        self.reverse_distance = 0.0
        self.after_reverse = 'SEARCH'
        self.state = 'START'
        self.state_since = 0.0
        self.create_timer(STEP, self.step)

    # ----- inputs -----
    def on_imu(self, msg):
        """Add up the turning rate to get the heading (zero at the start pad)."""
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.imu_time is None:
            self.heading = 0.0
        else:
            dt = stamp - self.imu_time
            if 0.0 < dt < 0.5:
                self.heading = nav.wrap_angle(self.heading + msg.angular_velocity.z * dt)
        self.imu_time = stamp

    def on_odom(self, msg):
        """Move the pose by the distance the wheels report, along the gyro heading."""
        p = msg.pose.pose
        q = p.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        if self.heading is None:
            return
        if self.pose is None:
            self.pose = (0.0, 0.0, self.heading)
        else:
            dx = p.position.x - self.last_odom[0]
            dy = p.position.y - self.last_odom[1]
            # distance driven forwards (negative when reversing), by the odometry's own heading
            forward = dx * math.cos(self.last_odom[2]) + dy * math.sin(self.last_odom[2])
            self.pose = nav.advance(self.pose, forward, self.heading)
        self.last_odom = (p.position.x, p.position.y, yaw)

    def on_scan(self, msg):
        """Keep the newest LiDAR scan."""
        self.scan = msg

    def on_image(self, msg):
        """Keep the newest camera image as an RGB array."""
        self.rgb = vision.image_to_rgb(msg)

    # ----- helpers -----
    def now(self):
        """Return the simulation time in seconds."""
        return self.get_clock().now().nanoseconds * 1e-9

    def go(self, state):
        """Switch state and remember when."""
        if state != self.state:
            where = ''
            if self.pose is not None:
                where = (f' at ({self.pose[0]:.2f}, {self.pose[1]:.2f}, '
                         f'{math.degrees(self.pose[2]):.0f} deg)')
            self.get_logger().info(
                f'{state}' + (f' ({self.target[0]})' if self.target else '') + where)
        if state == 'MEASURE':
            self.debug_count = 0
        if state == 'SEARCH':
            self.spun = 0.0
            self.last_yaw = None
        self.state = state
        self.state_since = self.now()

    def drive(self, linear, angular):
        """Publish one velocity command (the controller fills in the time stamp)."""
        self.last_turn = angular
        msg = TwistStamped()
        msg.twist.linear.x = float(linear)
        msg.twist.angular.z = float(angular)
        self.publisher.publish(msg)

    def correct_pose(self):
        """Every second, move the pose to where the LiDAR scan fits the known map best."""
        if not (-1.4 < self.pose[0] < 6.6 and abs(self.pose[1]) < 4.0):
            self.get_logger().warn('  the position ran off the map: searching again from the bay')
            self.pose = (3.9, 0.0, self.pose[2])      # wheels were spinning against something
            self.bad_fixes = 3                        # so search widely
        spinning = abs(self.last_turn) > 0.15 and self.bad_fixes < 3
        if self.now() - self.last_fix < FIX_INTERVAL or spinning:
            return
        self.last_fix = self.now()
        lost = self.bad_fixes >= 3
        search = self.locator.relocate if lost else self.locator.fix
        result = search(self.pose, self.scan.ranges, self.scan.angle_min,
                        self.scan.angle_increment)
        if result is None:
            self.bad_fixes += 1
            return
        x, y, yaw, cost = result
        moved = math.hypot(x - self.pose[0], y - self.pose[1])
        turned = math.degrees(nav.wrap_angle(yaw - self.pose[2]))
        if not lost and (moved > 0.45 or abs(turned) > 13.0):
            self.bad_fixes += 1
            self.get_logger().warn(f'  ignoring a position fix that moves {moved:.2f} m')
            return
        self.bad_fixes = 0
        if moved > 0.05 or abs(turned) > 3.0:
            self.get_logger().info(
                f'  position fix: moved {moved:.2f} m, turned {turned:+.1f} deg '
                f'(match {cost:.3f})')
        self.pose = (x, y, yaw)
        self.heading = yaw
        self.good_fix_at = self.now()
        if moved > 0.2 and self.state in ('MEASURE', 'TRAVEL', 'ALIGN') and self.target:
            # the object was measured from a wrong position: look at it again
            self.get_logger().info('  the position was wrong: measuring the object again')
            self.move_arms(FOLD_ANGLE)
            self.searches = 0
            self.spun = 0.0
            self.last_yaw = None
            self.go('SEARCH')

    def set_arms(self, angle):
        """Move both arms together to this angle from straight ahead (pi is folded back)."""
        self.left_arm.publish(Float64(data=float(angle)))
        self.right_arm.publish(Float64(data=float(-angle)))

    def elapsed(self):
        """Seconds since the state started."""
        return self.now() - self.state_since

    def next_target(self):
        """Take the next object from the list, or finish."""
        if not self.remaining and not self.rechecked:
            self.rechecked = True       # a sphere can creep out of the bay: look at each one again
            self.remaining = list(self.everything)
        if not self.remaining:
            self.target = None
            self.get_logger().info('all objects handled, driving back to the start pad')
            home = nav.plan_route(self.pose[:2], (0.0, 0.0), locate.OBSTACLES)
            self.route = home or [(0.0, 0.0)]
            self.after_travel = 'DONE'
            self.go('TRAVEL')
            return
        self.target = self.remaining.pop(0)
        self.path = []
        self.searches = 0
        self.spun = 0.0
        self.last_yaw = None
        self.go('SEARCH')

    def see_target(self):
        """Return the blob of the current object's colour, or None."""
        if self.rgb is None:
            return None
        blob = vision.find_blob(self.rgb, self.target[1])
        if blob is not None and blob[1] < 19.0 * self.target[2]:
            return None     # too small to be the object in this arena (more than 12 m away)
        return blob

    def start_reverse(self, distance, after):
        """Back straight up by the distance, then go to the state after."""
        self.reverse_from = self.pose[:2]
        self.reverse_distance = distance
        self.after_reverse = after
        self.go('REVERSE')

    # ----- main loop -----
    def step(self):
        """Run one decision of the state machine."""
        if self.pose is None or self.scan is None or self.rgb is None:
            return
        self.correct_pose()
        self.set_arms(self.arm_angle)
        if self.state == 'START':
            self.next_target()
        handler = getattr(self, 'do_' + self.state.lower(), None)
        if handler is None:
            self.drive(0.0, 0.0)
        else:
            handler()

    def move_arms(self, angle):
        """Tell the arms to go to this angle; they keep being told every step."""
        self.arm_angle = angle
        self.arms_since = self.now()

    @staticmethod
    def in_bay(point):
        """Return True if the point is inside the loading bay."""
        return 4.3 <= point[0] <= 5.4 and abs(point[1]) <= 0.45

    def do_fold(self):
        """
        Wait for the arms to fold back, then look at the object again.

        If it is not in the bay the measuring finds it and it is pushed again.
        """
        self.drive(0.0, 0.0)
        if self.elapsed() >= ARM_TIME:
            name = self.target[0]
            self.tries[name] = self.tries.get(name, 0) + 1
            if self.tries[name] < MAX_TRIES:
                self.remaining.insert(0, self.target)
            self.next_target()

    def do_done(self):
        """Stand still."""
        self.drive(0.0, 0.0)

    def do_search(self):
        """Spin until the object's colour is seen."""
        blob = self.see_target()
        if blob is not None:
            self.samples = []
            self.lost = 0
            self.sighting = None
            self.go('MEASURE')
            return
        yaw = self.pose[2]
        if self.last_yaw is not None:
            self.spun += abs(nav.wrap_angle(yaw - self.last_yaw))
        self.last_yaw = yaw
        if self.spun > 2 * math.pi + 0.3:
            self.spun = 0.0
            self.searches += 1
            if self.searches >= 3:
                self.get_logger().warn(f'could not find {self.target[0]}, skipping it')
                self.next_target()
                return
            self.go('WANDER')   # nothing seen: drive forward a little for a new view
            return
        self.drive(0.0, SEARCH_SPEED)

    def do_wander(self):
        """Drive forward a little to get a different view, then search again."""
        if self.elapsed() > 4.0:
            self.go('SEARCH')
            return
        turn = nav.avoid_turn(self.scan.ranges, self.scan.angle_min, self.scan.angle_increment,
                              self.scan.range_max, AVOID_DISTANCE)
        if turn is not None:
            self.drive(0.0, turn)
        else:
            self.drive(TRAVEL_SPEED, 0.0)

    def do_measure(self):
        """Turn to centre the object in the image, then average its position over a second."""
        blob = self.see_target()
        if blob is None:
            self.drive(0.0, 0.0)
            self.lost += 1
            if self.lost > 15:
                if self.sighting is not None:
                    self.close_in()     # only a speck in the image: go closer to where it was
                else:
                    self.go('SEARCH')
            return
        centre, width, _ = blob
        self.sighting = self.pose[2] + nav.blob_bearing(centre)
        if abs(centre - nav.IMAGE_WIDTH / 2) > 25 and self.elapsed() < 20.0:
            # an object at the edge of the image is cut off, which makes it look too far away
            self.samples = []
            self.debug_count += 1
            if self.debug_count % 10 == 1:
                self.get_logger().info(
                    f'  centring: blob column {centre:.0f}, width {width:.0f} px, '
                    f'yaw {math.degrees(self.pose[2]):.0f} deg')
            self.drive(0.0, nav.clamp(0.006 * (nav.IMAGE_WIDTH / 2 - centre), -0.5, 0.5))
            return
        self.drive(0.0, 0.0)
        if width > 240:     # too close: the object fills the image and the size is wrong
            self.start_reverse(0.6, 'SEARCH')
            return
        bearing = nav.blob_bearing(centre)
        distance = nav.blob_range(width, self.target[2], bearing)
        self.samples.append(nav.object_position(self.pose, bearing, distance))
        if len(self.samples) == 1:
            self.get_logger().info(
                f'  measuring from ({self.pose[0]:.2f}, {self.pose[1]:.2f}, '
                f'{math.degrees(self.pose[2]):.0f} deg): blob column {centre:.0f}, '
                f'width {width:.0f} px, bearing {math.degrees(bearing):.0f} deg, '
                f'distance {distance:.2f} m')
        if len(self.samples) < 10:
            return
        xs = sorted(s[0] for s in self.samples)
        ys = sorted(s[1] for s in self.samples)
        self.obj = (xs[len(xs) // 2], ys[len(ys) // 2])
        if self.in_bay(self.obj) or self.sees_into_bay():
            self.get_logger().info(f'{self.target[0]} is in the bay')
            self.next_target()
            return
        overshoot = max(-1.4 - self.obj[0], self.obj[0] - 6.6, abs(self.obj[1]) - 4.0)
        if overshoot > 1.5:
            # nothing is out there: the object is partly hidden and looks too far away
            self.get_logger().warn(f'{self.target[0]}: that estimate is outside the arena, '
                                   'moving on')
            self.next_target()
            return
        if overshoot > 0.0:
            # a far object near a wall: the size is too coarse, so keep the point inside
            self.obj = (min(max(self.obj[0], -1.2), 6.4), min(max(self.obj[1], -3.8), 3.8))
        away = math.hypot(self.obj[0] - self.pose[0], self.obj[1] - self.pose[1])
        if away > FAR:
            self.approach()     # the size in the image is too coarse at this range
        else:
            self.plan_leg()

    def sees_into_bay(self):
        """
        Return True if the object is seen through the bay mouth and looks deeper than it.

        Nothing can be seen beyond the back wall, so this must be an object in the bay that
        is partly hidden behind another one, which makes it look too small and too far away.
        """
        heading = self.sighting
        if heading is None or math.cos(heading) < 0.3 or self.pose[0] > 4.0 or self.obj[0] < 5.0:
            return False
        y_mouth = self.pose[1] + math.tan(heading) * (4.2 - self.pose[0])
        return abs(y_mouth) < 0.5

    def close_in(self):
        """Drive towards an object too small in the image to measure, then look again."""
        heading = self.sighting
        self.sighting = None
        for reach in (2.5, 1.8, 1.2):
            point = (self.pose[0] + reach * math.cos(heading),
                     self.pose[1] + reach * math.sin(heading))
            if not nav.staging_is_clear(point, locate.OBSTACLES):
                continue
            route = nav.plan_route(self.pose[:2], point, locate.OBSTACLES)
            if route is not None:
                self.route = route
                self.after_travel = 'SEARCH'
                self.get_logger().info(
                    f'{self.target[0]} is too small to measure, moving closer to it')
                self.go('TRAVEL')
                return
        self.go('SEARCH')

    def approach(self):
        """Drive to a point 1.5 m short of a far object, then measure it again."""
        dx, dy = self.obj[0] - self.pose[0], self.obj[1] - self.pose[1]
        away = math.hypot(dx, dy)
        keep = [(self.obj[0], self.obj[1], self.target[3] + 0.1)]
        best = None
        # an object in the bay can only be seen from the front, through the mouth
        angles = range(150, 211, 15) if self.obj[0] >= 4.0 else range(0, 360, 15)
        for degrees in angles:      # try spots 1.5 m from the object
            angle = math.radians(degrees)
            point = (self.obj[0] + 1.5 * math.cos(angle), self.obj[1] + 1.5 * math.sin(angle))
            route = nav.plan_route(self.pose[:2], point, locate.OBSTACLES, keep)
            if route is None or not nav.staging_is_clear(point, locate.OBSTACLES) or any(
                    nav.segment_gap((ox, oy), point, self.obj) < size + 0.1
                    for ox, oy, size in locate.OBSTACLES):
                continue        # no route, or something is in the way of the camera
            length = sum(math.hypot(q[0] - p[0], q[1] - p[1])
                         for p, q in zip([tuple(self.pose[:2])] + route, route))
            if best is None or length < best[0]:
                best = (length, route)
        if best is None:
            point = (self.pose[0] + dx / away * (away - 1.5),
                     self.pose[1] + dy / away * (away - 1.5))
            self.route = nav.detour(self.pose[:2], point, self.obj, 0.5)
        else:
            self.route = best[1]
        self.after_travel = 'SEARCH'
        self.get_logger().info(
            f'{self.target[0]} is about {away:.1f} m away, moving closer to measure it again')
        self.go('TRAVEL')

    def plan_leg(self):
        """Plan the path the object is pushed along and the travel to the point behind it."""
        name, _, _, radius, goal = self.target
        waypoint = (WAYPOINT_X, goal[1])
        lined_up = self.obj[0] >= WAYPOINT_X - 0.3 and abs(self.obj[1] - goal[1]) < 0.3
        if lined_up:
            self.path = [self.obj, goal]
        else:
            self.path = nav.stage_path(self.obj, waypoint, goal, radius, locate.OBSTACLES,
                                       STAGE_GAP)
        # the small objects slide off the arms on a sharp bend; the big sphere sits firmly
        # between them, but not round a turn of nearly 80 degrees
        limit = math.radians(50) if radius < 0.2 else math.radians(75)
        self.path = nav.soften_corners(self.path, locate.OBSTACLES, radius, limit=limit)
        point, heading = nav.push_point(self.obj, self.path[1], radius, STAGE_GAP)
        self.push_heading = heading
        self.route = nav.plan_route(self.pose[:2], point, locate.OBSTACLES,
                                    [(self.obj[0], self.obj[1], radius + 0.1)])
        if self.route is None:
            self.route = nav.detour(self.pose[:2], point, self.obj, KEEP_OUT)
        self.after_travel = 'ALIGN'
        self.get_logger().info(
            f'{name} at ({self.obj[0]:.2f}, {self.obj[1]:.2f}), pushing it along '
            + ' then '.join(f'({p[0]:.2f}, {p[1]:.2f})' for p in self.path[1:]))
        self.go('TRAVEL')

    def do_travel(self):
        """Drive to the point behind the object, avoiding obstacles."""
        again = 'DONE' if self.after_travel == 'DONE' else 'SEARCH'    # DONE: on the way home
        if self.elapsed() > 150.0:
            self.get_logger().warn('travel took too long, looking again')
            self.go(again)
            return
        point = self.route[0]
        final = len(self.route) == 1
        _, _, distance = nav.drive_command(self.pose, point, TRAVEL_SPEED)
        if distance < (0.12 if final else 0.2):
            self.route.pop(0)
            if not self.route:
                if self.after_travel == 'ALIGN':
                    self.move_arms(nav.ARM_ANGLE)   # at the staging point: open the arms
                self.go(self.after_travel)
            return
        if self.stuck():
            self.get_logger().warn('not getting anywhere, backing up and looking again')
            self.start_reverse(0.5, again)
            return
        near_object = self.target is not None and math.hypot(
            self.obj[0] - self.pose[0], self.obj[1] - self.pose[1]) < 1.4
        turn = None
        if not near_object:
            turn = nav.avoid_turn(self.scan.ranges, self.scan.angle_min,
                                  self.scan.angle_increment, self.scan.range_max,
                                  TRAVEL_AVOID)
        if turn is not None:
            self.avoid_until = self.now() + 1.5
            self.drive(0.0, turn)
            mode = 'swerving round something'
        elif self.now() < self.avoid_until:
            self.drive(0.15, 0.0)       # keep going straight for a moment to clear it
            mode = 'clearing it'
        else:
            linear, angular, _ = nav.drive_command(self.pose, point, TRAVEL_SPEED)
            self.drive(linear, angular)
            mode = f'following the route at {linear:.2f} m/s, turning {angular:.2f} rad/s'
        if self.now() - self.travel_logged > 5.0:
            self.travel_logged = self.now()
            self.get_logger().info(
                f'  travelling: at ({self.pose[0]:.2f}, {self.pose[1]:.2f}, '
                f'{math.degrees(self.pose[2]):.0f} deg) to ({point[0]:.2f}, {point[1]:.2f}), '
                f'{distance:.2f} m to go, {mode}')

    def stuck(self):
        """Return True if the robot has barely moved for 12 seconds of travelling."""
        now = self.now()
        if self.progress is None or self.state_since > self.progress[1]:
            self.progress = (self.pose[:2], max(now, self.state_since))
            return False
        moved = math.hypot(self.pose[0] - self.progress[0][0],
                           self.pose[1] - self.progress[0][1])
        if moved > 0.2:
            self.progress = (self.pose[:2], now)
            return False
        return now - self.progress[1] > 12.0

    def do_align(self):
        """Turn to face the way the object will be pushed."""
        angular, error = nav.turn_command(self.pose, self.push_heading)
        arms_ready = self.now() - self.arms_since >= ARM_TIME
        confirmed = self.now() - self.good_fix_at < 3.0     # the LiDAR agrees with the position
        if (abs(error) < 0.05 and arms_ready and confirmed) or self.elapsed() > 60.0:
            self.drive(0.0, 0.0)
            self.touched = False
            self.go('PUSH')
            return
        self.drive(0.0, angular)

    def front_gap(self, radius):
        """Return how far the object has rolled ahead of the arms (0 if touching), or None."""
        ahead = nav.carried_point((0.0, 0.0, 0.0), radius)[0]
        touching = ahead - radius + 0.09    # LiDAR range to the surface when the object touches
        scan = self.scan
        near = nav.sector_ranges(scan.ranges, scan.angle_min, scan.angle_increment,
                                 -0.15, 0.15, scan.range_max)
        seen = min(near) if near else scan.range_max
        if seen > touching + 1.0:
            return None
        return max(0.0, seen - touching)

    def push_speed(self, radius):
        """Creep up to the object, then speed up gently and keep it touching the arms."""
        gap = self.front_gap(radius)
        if not self.touched:
            if (gap is not None and gap < 0.03) or self.elapsed() > 30.0:
                self.touched = True
                self.touched_at = self.now()
            return APPROACH_SPEED
        speed = min(PUSH_SPEED, APPROACH_SPEED + RAMP * (self.now() - self.touched_at))
        if gap is not None:
            speed += CATCH_UP * gap
        return min(speed, MAX_PUSH)

    def do_push(self):
        """Push the object along the path without letting it roll away from the arms."""
        radius = self.target[3]
        carried = nav.carried_point(self.pose, radius)
        # a sphere is let go once it is between the bay walls and far enough in
        released = ('sphere' in self.target[0] and carried[0] >= RELEASE_X
                    and abs(carried[1]) < 0.55)
        outside = not (-1.4 < carried[0] < 6.6 and abs(carried[1]) < 4.0)  # stuck, wheels spinning
        aim = nav.path_target(self.path, carried, LOOKAHEAD)
        # the object is far from the route: the wheels are spinning against something and
        # the position is wrong. Stop, and search for the real position again.
        off_route = math.hypot(aim[0] - carried[0], aim[1] - carried[1]) > 1.3
        if released or nav.reached_end(self.path, carried, GOAL_TOLERANCE) \
                or self.elapsed() > 120.0 or outside or off_route:
            if off_route:
                self.get_logger().warn('  the object is far off the route: stopping to '
                                       'check the position')
                self.bad_fixes = 3
            self.drive(0.0, 0.0)
            self.go('SETTLE')
            return
        heading = math.atan2(aim[1] - carried[1], aim[0] - carried[0])
        error = nav.wrap_angle(heading - self.pose[2])
        if self.now() - self.last_report > 3.0:
            self.last_report = self.now()
            self.get_logger().info(
                f'  pushing: robot ({self.pose[0]:.2f}, {self.pose[1]:.2f}, '
                f'{math.degrees(self.pose[2]):.0f} deg), object about ({carried[0]:.2f}, '
                f'{carried[1]:.2f}), aiming at ({aim[0]:.2f}, {aim[1]:.2f})')
        speed = self.push_speed(radius)
        if 'sphere' in self.target[0] and carried[0] >= SLOW_X:
            speed = min(speed, SLOW_PUSH)
        self.drive(speed, nav.clamp(1.5 * error, -0.3, 0.3))

    def do_settle(self):
        """Stand still for a moment so the object comes to rest against the back wall."""
        self.drive(0.0, 0.0)
        if self.elapsed() >= SETTLE_TIME:
            self.start_reverse(0.9, 'NEXT')

    def do_reverse(self):
        """Back straight up, then carry on."""
        moved = math.hypot(self.pose[0] - self.reverse_from[0],
                           self.pose[1] - self.reverse_from[1])
        # after a push, keep backing until the robot is out of the bay: spinning in there
        # would knock the objects about. Give up after a while in case it is stuck.
        inside = self.after_reverse == 'NEXT' and self.pose[0] > 3.9 and abs(self.pose[1]) < 0.8
        if (moved >= self.reverse_distance and not inside) \
                or self.elapsed() > (25.0 if inside else 20.0):
            self.drive(0.0, 0.0)
            if self.after_reverse == 'NEXT':
                self.move_arms(FOLD_ANGLE)      # the object is in: fold the arms back
                self.go('FOLD')
            else:
                self.go(self.after_reverse)
            return
        self.drive(-REVERSE_SPEED, 0.0)


def main():
    """Run the autonomy node until Ctrl+C, then stop the robot."""
    rclpy.init()
    node = BayAutonomy()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.drive(0.0, 0.0)
        node.destroy_node()
        rclpy.try_shutdown()
