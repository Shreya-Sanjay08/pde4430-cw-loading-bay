# pde4430-cw-loading-bay

Coursework for PDE4430 Mobile Robotics (MSc Robotics, Middlesex University Dubai, 2026-27):
a simulated mobile robot that pushes objects into a loading bay in Gazebo.

**Stack:** ROS 2 Jazzy, Gazebo Harmonic, Ubuntu 24.04.

## Status

Work in progress. The build plan and milestones are in [`build.md`](build.md).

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

To be written as the design is built (see the milestone plan).

## Testing

Pull requests run `colcon build` and `colcon test` in GitHub Actions. Simulation trials are run
locally in the VM.
