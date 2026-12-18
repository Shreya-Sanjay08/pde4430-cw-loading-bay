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

from bay_bot_autonomy import navigation as nav
from bay_bot_autonomy import vision
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import Image, Imu, LaserScan

STEP = 0.1              # seconds between decisions
SEARCH_SPEED = 0.5      # rad/s while spinning to look for an object
TRAVEL_SPEED = 0.2      # m/s
PUSH_SPEED = 0.15       # m/s
REVERSE_SPEED = 0.2     # m/s
STAGE_GAP = 0.55        # robot stops this far from the object surface before pushing
LOOKAHEAD = 0.7         # the pushed object is steered toward the path this far ahead
SETTLE_TIME = 1.0        # seconds to wait at the end of a push before reversing
GOAL_TOLERANCE = 0.15   # the push ends when the pushed object is this close to the goal
AVOID_DISTANCE = 0.9    # an obstacle this close ahead of the LiDAR makes the robot turn away
FAR = 2.4              # objects further than this are measured again from closer
KEEP_OUT = 0.9          # keep this far from the target object when driving round it

# Bay in the pad frame: the opening is 4.2 m ahead of the start, the bay is 1.0 m wide.
WAYPOINT_X = 3.3        # waypoint 0.9 m in front of the opening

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

        # Which objects to deliver, in order. Example: -p objects:="['large_sphere']"
        self.declare_parameter('objects', [t[0] for t in TARGETS])
        wanted = list(self.get_parameter('objects').value)
        self.remaining = [t for name in wanted for t in TARGETS if t[0] == name]
        self.target = None
        self.path = []          # route the object is pushed along: start, waypoint, goal
        self.last_report = 0.0
        self.obj = None         # latest estimate of the object position
        self.route = []
        self.samples = []
        self.lost = 0
        self.spun = 0.0
        self.searches = 0
        self.last_yaw = None
        self.avoid_until = 0.0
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
            self.get_logger().info(f'{state}' + (f' ({self.target[0]})' if self.target else ''))
        if state == 'MEASURE':
            self.debug_count = 0
        if state == 'SEARCH':
            self.spun = 0.0
            self.last_yaw = None
        self.state = state
        self.state_since = self.now()

    def drive(self, linear, angular):
        """Publish one velocity command (the controller fills in the time stamp)."""
        msg = TwistStamped()
        msg.twist.linear.x = float(linear)
        msg.twist.angular.z = float(angular)
        self.publisher.publish(msg)

    def elapsed(self):
        """Seconds since the state started."""
        return self.now() - self.state_since

    def next_target(self):
        """Take the next object from the list, or finish."""
        if not self.remaining:
            self.target = None
            self.go('DONE')
            self.get_logger().info('all objects handled')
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
        return vision.find_blob(self.rgb, self.target[1])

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
        if self.state == 'START':
            self.next_target()
        handler = getattr(self, 'do_' + self.state.lower(), None)
        if handler is None:
            self.drive(0.0, 0.0)
        else:
            handler()

    def do_done(self):
        """Stand still."""
        self.drive(0.0, 0.0)

    def do_search(self):
        """Spin until the object's colour is seen."""
        blob = self.see_target()
        if blob is not None:
            self.samples = []
            self.lost = 0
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
                self.go('SEARCH')
            return
        centre, width, _ = blob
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
        away = math.hypot(self.obj[0] - self.pose[0], self.obj[1] - self.pose[1])
        if away > FAR:
            self.approach()     # the size in the image is too coarse at this range
        else:
            self.plan_leg()

    def approach(self):
        """Drive to a point 1.5 m short of a far object, then measure it again."""
        dx, dy = self.obj[0] - self.pose[0], self.obj[1] - self.pose[1]
        away = math.hypot(dx, dy)
        point = (self.pose[0] + dx / away * (away - 1.5), self.pose[1] + dy / away * (away - 1.5))
        self.route = nav.detour(self.pose[:2], point, self.obj, 0.5)
        self.after_travel = 'SEARCH'
        self.get_logger().info(
            f'{self.target[0]} is about {away:.1f} m away, moving closer to measure it again')
        self.go('TRAVEL')

    def plan_leg(self):
        """Plan the path the object is pushed along and the travel to the point behind it."""
        name, _, _, radius, goal = self.target
        waypoint = (WAYPOINT_X, goal[1])
        lined_up = self.obj[0] >= WAYPOINT_X - 0.3 and abs(self.obj[1] - goal[1]) < 0.3
        self.path = [self.obj, goal] if lined_up else [self.obj, waypoint, goal]
        point, heading = nav.push_point(self.obj, self.path[1], radius, STAGE_GAP)
        self.push_heading = heading
        self.route = nav.detour(self.pose[:2], point, self.obj, KEEP_OUT)
        self.after_travel = 'ALIGN'
        self.get_logger().info(
            f'{name} at ({self.obj[0]:.2f}, {self.obj[1]:.2f}), pushing it along '
            + ' then '.join(f'({p[0]:.2f}, {p[1]:.2f})' for p in self.path[1:]))
        self.go('TRAVEL')

    def do_travel(self):
        """Drive to the point behind the object, avoiding obstacles."""
        if self.elapsed() > 150.0:
            self.get_logger().warn('travel took too long, looking again')
            self.go('SEARCH')
            return
        point = self.route[0]
        final = len(self.route) == 1
        _, _, distance = nav.drive_command(self.pose, point, TRAVEL_SPEED)
        if distance < (0.12 if final else 0.2):
            self.route.pop(0)
            if not self.route:
                self.go(self.after_travel)
            return
        if self.stuck():
            self.get_logger().warn('not getting anywhere, backing up and looking again')
            self.start_reverse(0.5, 'SEARCH')
            return
        near_object = math.hypot(self.obj[0] - self.pose[0], self.obj[1] - self.pose[1]) < 1.4
        turn = None
        if not near_object:
            turn = nav.avoid_turn(self.scan.ranges, self.scan.angle_min,
                                  self.scan.angle_increment, self.scan.range_max,
                                  AVOID_DISTANCE)
        if turn is not None:
            self.avoid_until = self.now() + 1.5
            self.drive(0.0, turn)
        elif self.now() < self.avoid_until:
            self.drive(0.15, 0.0)       # keep going straight for a moment to clear it
        else:
            linear, angular, _ = nav.drive_command(self.pose, point, TRAVEL_SPEED)
            self.drive(linear, angular)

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
        if abs(error) < 0.05 or self.elapsed() > 25.0:
            self.drive(0.0, 0.0)
            self.go('PUSH')
            return
        self.drive(0.0, angular)

    def do_push(self):
        """Push the object along the path without stopping, so that it cannot roll away."""
        radius = self.target[3]
        carried = nav.carried_point(self.pose, radius)
        goal = self.path[-1]
        if math.hypot(goal[0] - carried[0], goal[1] - carried[1]) <= GOAL_TOLERANCE \
                or self.elapsed() > 120.0:
            self.drive(0.0, 0.0)
            self.go('SETTLE')
            return
        aim = nav.path_target(self.path, carried, LOOKAHEAD)
        heading = math.atan2(aim[1] - carried[1], aim[0] - carried[0])
        error = nav.wrap_angle(heading - self.pose[2])
        if self.now() - self.last_report > 3.0:
            self.last_report = self.now()
            self.get_logger().info(
                f'  pushing: robot ({self.pose[0]:.2f}, {self.pose[1]:.2f}, '
                f'{math.degrees(self.pose[2]):.0f} deg), object about ({carried[0]:.2f}, '
                f'{carried[1]:.2f}), aiming at ({aim[0]:.2f}, {aim[1]:.2f})')
        self.drive(PUSH_SPEED, nav.clamp(1.5 * error, -0.3, 0.3))

    def do_settle(self):
        """Stand still for a moment so the object comes to rest against the back wall."""
        self.drive(0.0, 0.0)
        if self.elapsed() >= SETTLE_TIME:
            self.start_reverse(0.9, 'NEXT')

    def do_reverse(self):
        """Back straight up, then carry on."""
        moved = math.hypot(self.pose[0] - self.reverse_from[0],
                           self.pose[1] - self.reverse_from[1])
        if moved >= self.reverse_distance:
            self.drive(0.0, 0.0)
            if self.after_reverse == 'NEXT':
                self.next_target()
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
