# pde4430-cw-loading-bay

Coursework for PDE4430 Mobile Robotics (MSc Robotics, Middlesex University Dubai, 2026-27).

A simulated robot that finds three objects (a large sphere, a small sphere and a cylinder) and
pushes them into a loading bay in Gazebo. Nobody drives it. It works on its own.

**Tools:** ROS 2 Jazzy, Gazebo Harmonic, Ubuntu 24.04.

**Video (5 minutes, with voice-over):** _link added here after upload_

## What the robot does

1. It turns on the spot until its camera sees an object.
2. It works out where the object is from the picture.
3. It plans a way round the obstacles to a spot behind the object, opens its two arms, and pushes
   the object through the opening into the bay.
4. It backs out, closes the arms and goes for the next object.
5. At the end it checks that all three objects are still in the bay, pushes back any that rolled
   out, and drives back to the start.

The robot is never told where the objects are. It only uses its own sensors: the camera, the
LiDAR (a laser that measures distance to walls), the IMU (it measures turning) and the wheel
odometry (it counts wheel turns to estimate movement).

## Folders

| Folder | What is in it |
|---|---|
| `bay_bot_description` | The robot model |
| `bay_bot_bringup` | Launch file and settings for the simulation |
| `bay_bot_autonomy` | The robot's own programs (nodes) |

## Install

```bash
sudo apt update
sudo apt install ros-jazzy-desktop ros-jazzy-ros-gz ros-jazzy-xacro \
  ros-jazzy-ros2-control ros-jazzy-ros2-controllers ros-jazzy-gz-ros2-control

mkdir -p ~/pde4430_ws/src && cd ~/pde4430_ws/src
git clone https://github.com/sameerkishore/ros2_assessment_world.git
git clone https://github.com/shreya-sanjay08/pde4430-cw-loading-bay.git

cd ~/pde4430_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## How to run it

Open two terminals. In each one, type `cd ~/pde4430_ws && source install/setup.bash`.

**Terminal 1: start the simulation.** Wait until the robot appears on the start pad.

```bash
ros2 launch bay_bot_bringup sim.launch.py
```

**Terminal 2: start the robot's program.**

```bash
ros2 run bay_bot_autonomy bay_autonomy
```

This uses the normal object positions. A full run takes about 10 minutes because the simulation
runs slowly in a virtual machine. The program prints `DONE` when the robot is back at the start.

### Random object positions

To test other positions, open a third terminal. Run this after Gazebo has started and before
starting the robot's program. Use any whole number for `N`:

```bash
ros2 launch assessment_bay spawn_objects.launch.py layout:=random seed:=N
```

### Driving by hand and looking at the sensors

```bash
ros2 run bay_bot_autonomy teleop_keyboard
ros2 run bay_bot_autonomy monitor
ros2 launch bay_bot_bringup sim.launch.py rviz:=true
```

`teleop_keyboard` drives with the keys (w forward, s back, a and d turn, space stop, x quit).
`monitor` prints the speed, position and nearest obstacle every second. `rviz:=true` opens a
window showing the robot, the laser scan and the camera picture.

## Design and architecture

### The programs (nodes)

| Node | Made by | What it does |
|---|---|---|
| `bay_autonomy` | us | Does everything: sees the objects, works out where the robot is, plans, drives and pushes |
| `teleop_keyboard` | us | Sends drive commands from the keyboard |
| `monitor` | us | Prints a short summary of speed and distance to obstacles |
| `diff_drive_controller`, `joint_state_broadcaster` | ros2_control | Turn the wheels and report the wheel movement |
| `robot_state_publisher` | ROS 2 | Shares where each part of the robot is |
| `ros_gz_bridge` | ROS 2 | Passes messages between Gazebo and ROS 2 |

Apart from our own programs we only use standard ROS 2 packages. We chose `ros2_control` because
it is the usual way to drive wheels and it also gives us odometry. We chose `ros_gz_bridge`
because it is the standard link between Gazebo and ROS 2.

### The messages (topics)

| Topic | Type | Sent by | Used by |
|---|---|---|---|
| `/cmd_vel` | `TwistStamped` | `bay_autonomy`, `teleop_keyboard` | `diff_drive_controller` |
| `/odom` | `Odometry` | `diff_drive_controller` | `bay_autonomy`, `monitor` |
| `/imu` | `Imu` | Gazebo (through the bridge) | `bay_autonomy` |
| `/scan` | `LaserScan` | Gazebo (through the bridge) | `bay_autonomy`, `monitor`, RViz |
| `/camera/image_raw` | `Image` | Gazebo (through the bridge) | `bay_autonomy`, RViz |
| `/left_arm_cmd`, `/right_arm_cmd` | `Float64` | `bay_autonomy` | The arm joints in Gazebo |
| `/clock` | `Clock` | Gazebo (through the bridge) | All nodes |

### How the information flows

```
camera  ->  vision.py: finds the colour and size of the object  --+
LiDAR   ->  locate.py: compares the scan with the known map    ---+
IMU + odometry -> heading and position estimate                ---+-> bay_autonomy -> /cmd_vel and arms
```

### The code (`bay_bot_autonomy`)

| File | What it does |
|---|---|
| `bay_autonomy.py` | The main node. It moves through steps: search, measure, travel, align, push, settle, reverse, fold, done |
| `vision.py` | Finds the coloured objects in the camera picture |
| `locate.py` | Corrects the robot's position by comparing the laser scan with the map |
| `navigation.py` | Maths for object position, route planning and driving commands. It has no ROS code, so it can be tested on its own |
| `teleop_keyboard.py`, `keys.py`, `monitor.py` | Tools for the operator |

## Why we built it this way

- **The robot.** A small box on two driven wheels with a ball caster at the back. Two arms are
  hinged at the front. They are folded flat at the start so the robot fits in 0.5 x 0.5 m. When
  pushing, they open into a V (20 degrees each side) that holds a round object in the middle.
  The same V works for both spheres and the cylinder. More detail is in
  [docs/robot-design.md](docs/robot-design.md).
- **Finding objects.** The camera finds each object by its colour (blue, red, green). The
  distance comes from how wide the object looks. The laser beam passes over the small sphere,
  so only the camera can see it.
- **Knowing where it is.** The robot adds up its turning and wheel movement, but this slowly
  becomes wrong. Every second it compares the laser scan with a map of the walls, the bay and the
  nine obstacles, and corrects itself. If the correction keeps failing, it searches again from
  scratch.
- **Map knowledge.** The robot is given the map of the fixed obstacles and the bay. It is not
  told where the three objects are, and it is not told where it is.
- **Pushing.** The object is pushed along one smooth path to the back of the bay. If the object
  drifts away from the path, the robot stops, checks its position and tries again.
- **Safety.** The robot avoids obstacles using the laser, notices when it is stuck, has a time
  limit on every step, and gives up on an object after a few tries.
- **Simulation time.** Every node uses the simulation clock (`use_sim_time`).

## Results

Checked by watching Gazebo, not by trusting the printed messages.

| Layout | Result | Time |
|---|---|---|
| Normal positions | All three in the bay | about 10 minutes |
| Random, seed 7 | All three in the bay, robot back at the start | about 12 minutes |
| Random, seed 42 | All three in the bay, robot back at the start | about 9 minutes |
| Random, seed 21 | Failed: the large sphere starts next to the bay and ends outside it | n/a |

## Known problems

- **Objects roll.** There is no friction in the simulation, so objects keep rolling after they
  are touched. They can roll off the arms on a sharp turn or slowly leave the bay. The robot
  checks at the end and pushes back anything that left.
- **Large sphere next to the bay** (seed 21). The path passes close to a post, the sphere slips
  loose and rolls away. Pushing in two stages (line up with the opening first, then push straight
  in) would probably fix this, but it is not built.
- **Drift.** Wheel odometry becomes wrong when the wheels spin against something. The laser
  correction fixes it, but sometimes the robot has to reposition first.
- **Fixed map.** The robot expects this arena. A different arena would need a new map in
  `locate.py`.
- **Slow.** The simulation runs at about half speed in the virtual machine.

## The brief's rules

| Rule | How we follow it |
|---|---|
| No ground-truth positions in the robot's nodes | The nodes use only `/odom`, `/imu`, `/scan` and `/camera/image_raw` |
| Objects move only by touch | Only the pusher arms move the objects |
| World not edited | The `assessment_bay` world is used unchanged |
| Fits 0.5 x 0.5 m at the start | Arms are folded at spawn, and a unit test checks the size |
| `use_sim_time` | Set in the launch file and in our nodes |
| Other nodes explained | See the table of programs above |

## Testing

`colcon test` runs the unit tests and the style checks (flake8 and pep257). GitHub Actions runs
the build and the tests on every pull request. The robot runs themselves were done by hand in the
virtual machine.

Work was done on short branches, one per milestone, merged through pull requests with small
commits.
