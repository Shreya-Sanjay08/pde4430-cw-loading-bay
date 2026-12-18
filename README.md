# pde4430-cw-loading-bay (work in progress)

Coursework for PDE4430 Mobile Robotics (MSc Robotics, Middlesex University Dubai, 2026-27):
a simulated mobile robot that pushes objects into a loading bay in Gazebo.

> **Work in progress.** This link was submitted before the deadline. As the module leader
> advised, commits continue until the end of the grace period (Monday 21 December, 23:59 UK
> time). The latest commit on `main` is the version to mark.

**Stack:** ROS 2 Jazzy, Gazebo Harmonic, Ubuntu 24.04.

## Status

The robot model, simulation, keyboard driving, pusher, LiDAR, camera and RViz layout are built
and tested. The robot can be driven by hand to push the objects into the bay. An autonomous
mode (`bay_autonomy`: find an object with the camera, drive to it, push it into the bay) is
written and under test; it is not reliable yet. The build plan and milestones are in
[`build.md`](build.md).

## Packages

| Package | Contents |
|---|---|
| `bay_bot_description` | Robot model (xacro), RViz config |
| `bay_bot_bringup` | Launch files, `ros2_control` and bridge configuration |
| `bay_bot_autonomy` | Python nodes: operator tools, perception, behaviour |

## Setup

```bash
sudo apt update
sudo apt install ros-jazzy-desktop ros-jazzy-ros-gz ros-jazzy-xacro \
  ros-jazzy-ros2-control ros-jazzy-ros2-controllers ros-jazzy-gz-ros2-control \
  ros-jazzy-teleop-twist-keyboard

mkdir -p ~/pde4430_ws/src && cd ~/pde4430_ws/src
git clone https://github.com/sameerkishore/ros2_assessment_world.git
git clone https://github.com/shreya-sanjay08/pde4430-cw-loading-bay.git

cd ~/pde4430_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## Running

The supplied world starts with:

```bash
ros2 launch assessment_bay assessment_bay.launch.py
```

This shows the arena, the bay with its yellow strip, the nine obstacles and the three objects,
checked in the VM (the simulation runs at about 60% of real time there):

![assessment_bay world running in Gazebo](docs/world-check.png)

Show the robot model in RViz (wheel sliders included):

```bash
ros2 launch bay_bot_description display.launch.py
```

The model is described in [docs/robot-design.md](docs/robot-design.md).
Start the simulation with the robot on the start pad:

```bash
ros2 launch bay_bot_bringup sim.launch.py
```

Drive it from the keyboard in a second terminal (click in that terminal so it gets the keys):

```bash
ros2 run bay_bot_autonomy teleop_keyboard
```

`w` forward, `s` back, `a` / `d` turn left / right, `q` / `e` forward-and-turn, space stops,
`x` quits. A key keeps the robot moving until you press another key. The node publishes `TwistStamped` on `/cmd_vel`
(the diff-drive controller in ROS 2 Jazzy takes stamped messages).

### Sensors and operator tools

Add `rviz:=true` to open RViz with the robot, the LiDAR scan (red dots) and the camera image
(the view follows the robot from above):

```bash
ros2 launch bay_bot_bringup sim.launch.py rviz:=true
```

A text summary of speed, odometry and the nearest obstacle prints once a second:

```bash
ros2 run bay_bot_autonomy monitor
```

### Topics

| Topic | Type | Publisher | Subscriber |
|---|---|---|---|
| `/clock` | `rosgraph_msgs/Clock` | Gazebo, through the bridge | all nodes (`use_sim_time`) |
| `/cmd_vel` | `geometry_msgs/TwistStamped` | `teleop_keyboard` | `diff_drive_controller` |
| `/odom` | `nav_msgs/Odometry` | `diff_drive_controller` | `monitor` |
| `/tf` | `tf2_msgs/TFMessage` | `diff_drive_controller` (`odom` to `base_footprint`), `robot_state_publisher` (the links) | RViz |
| `/joint_states` | `sensor_msgs/JointState` | `joint_state_broadcaster` | `robot_state_publisher` |
| `/robot_description` | `std_msgs/String` | `robot_state_publisher` | RViz, spawn node |
| `/scan` | `sensor_msgs/LaserScan` | Gazebo, through the bridge | RViz, `monitor` |
| `/camera/image_raw` | `sensor_msgs/Image` | Gazebo, through the bridge | RViz |

Check any of them with `ros2 topic list`, `ros2 topic info <name>` and `ros2 topic echo <name>`.

## Approach and architecture

### Approach

The robot is a small differential-drive base with a fixed V-shaped pusher on the front. The
task is to push three objects (large sphere, small sphere, cylinder) into the loading bay
using contact only. The design choices follow from the physics of the objects:

- **V pusher, not a flat plate.** The two arms centre a round object and stop it sliding
  sideways. The arms are 0.28 m long and open at 50 degrees, so the large sphere (radius 0.3 m)
  touches them within the arm length.
- **Arms lower than 0.2 m.** The cylinder (radius 0.1 m, friction 0.5) tips over if it is
  pushed higher than about 0.2 m. The pusher top is 0.19 m.
- **Grippy arms (friction 1.0).** The large sphere rolls, so low friction lets it escape.
- **Fits 0.5 x 0.5 m.** The whole robot (about 0.49 x 0.44 m) fits the spawn footprint. A unit
  test checks this.
- **Chassis lifted 0.03 m.** The chassis box originally touched the floor and stopped the robot
  turning on the spot. A unit test keeps the underside at least 0.02 m above the floor.

The robot is driven by an operator with the keyboard. It carries a LiDAR and a camera, and an
RViz layout shows both outside Gazebo. No ground-truth poses are used by any robot node (the
supplied `bay_checker` is used only to check results). The autonomous mode is under test; see
[Limitations](#limitations).

### Architecture

```mermaid
flowchart LR
    subgraph Gazebo
        world[assessment_bay world<br/>objects, bay, physics]
        robot[bay_bot model]
        cm[controller_manager<br/>gz_ros2_control plugin]
        diff[diff_drive_controller]
        jsb[joint_state_broadcaster]
    end
    bridge[ros_gz_bridge<br/>parameter_bridge]
    rsp[robot_state_publisher]
    teleop[teleop_keyboard]
    monitor[monitor]
    rviz[rviz2]

    teleop -- "/cmd_vel TwistStamped" --> diff
    diff -- "/odom Odometry" --> monitor
    diff -- "/tf odom to base_footprint" --> rviz
    jsb -- "/joint_states" --> rsp
    rsp -- "/tf, /robot_description" --> rviz
    robot -- "gz /scan, /camera/image_raw, /clock" --> bridge
    bridge -- "/scan LaserScan" --> rviz
    bridge -- "/scan LaserScan" --> monitor
    bridge -- "/camera/image_raw Image" --> rviz
    bridge -- "/clock" --> teleop
```

The full topic list with types, publishers and subscribers is in [Topics](#topics). To see the
live graph run `rqt_graph` while the simulation is running.

| Node | Package | Role |
|---|---|---|
| `robot_state_publisher` | ROS | Reads the model and publishes the TF frames of its links |
| `ros_gz_sim create` | ROS | Spawns the robot on the start pad, then exits |
| `parameter_bridge` | ROS | Copies `/clock`, `/scan` and `/camera/image_raw` from Gazebo to ROS 2 |
| `controller_manager` | ros2_control | Runs inside Gazebo; loads the two controllers |
| `diff_drive_controller` | ros2_control | Turns `/cmd_vel` into wheel speeds, publishes `/odom` and TF |
| `joint_state_broadcaster` | ros2_control | Publishes the wheel angles as `/joint_states` |
| `teleop_keyboard` | `bay_bot_autonomy` | Our node: reads keys, publishes `TwistStamped` on `/cmd_vel` |
| `monitor` | `bay_bot_autonomy` | Our node: prints speed, odometry and nearest obstacle |
| `rviz2` | ROS | Optional: robot, LiDAR scan and camera image (`rviz:=true`) |

Only two nodes are our own Python code (`teleop_keyboard`, `monitor`). Everything else is
standard ROS 2 or ros2_control, so the code is small enough to explain line by line.

### Design decisions

- **ros2_control for driving.** It is the standard way to command wheels and gives odometry
  and TF for free.
- **Our own teleop node.** A third-party teleop package would need justifying and a key-hold
  mode that did not fit our controller timeout. Our node is about 60 lines and its key table has
  unit tests.
- **Latching keys.** A key stays active until the next key, and the last command is resent every
  0.1 s so the controller's 0.5 s timeout never stops the robot between key presses.
- **LiDAR on a mast.** The beam is 0.25 m above the floor, above the pusher arms (0.19 m), so
  the arms do not block it. At that height it sees walls and the larger objects but passes over
  the small sphere, which the camera covers.
- **Camera between the arms.** It looks forward from the front of the chassis (320 x 240,
  10 Hz) and sees all three objects.
- **Best Effort display QoS in RViz.** It connects to the bridged sensor topics regardless of
  their reliability setting.
- **`use_sim_time` on all nodes** so they follow Gazebo's clock.

### Rules of the brief

| Rule | How it is met |
|---|---|
| No ground-truth poses in robot nodes | Nodes use only `/odom`, `/scan`, `/camera/image_raw`. `bay_checker` is for checking only |
| Contact-only object movement | Objects are moved only by the pusher |
| World not edited | The world comes from `assessment_bay` unchanged |
| 0.5 x 0.5 m spawn footprint | Checked by a unit test |
| `use_sim_time` on nodes | Set in the launch file for the launched nodes and in the constructor of our two nodes |
| Third-party nodes justified | Only standard ROS 2 packages are used; teleop and monitor are our own |

### Limitations

- The autonomous mode (`ros2 run bay_bot_autonomy bay_autonomy`) is under test and does not yet
  place objects reliably. Its heading comes from the IMU gyro, its position from the wheel
  distance, and it assumes it starts on the start pad. The robot is reliably operated by hand.
- The large sphere rolls and can leave the bay again if it is pushed in only just past the
  strip. Pushing it to the back wall and reversing straight out works best.
- The LiDAR does not see the small sphere (it is below the beam). The camera does.
- Odometry is a wheel-based estimate and drifts, so it is not a true position.

## Testing

Pull requests run `colcon build` and `colcon test` in GitHub Actions. Simulation trials are run
locally in the VM.
