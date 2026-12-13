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

Drive it from the keyboard in a second terminal (click in the terminal so it gets the keys):

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true
```

`i` forward, `,` back, `j` / `l` turn, `k` stop. `stamped:=true` is needed because the
diff-drive controller in ROS 2 Jazzy takes `TwistStamped` messages.

`teleop_twist_keyboard` is a standard ROS package. It is used here only as a
manual driving tool; the autonomous part will not depend on it.

## Approach and architecture

To be written as the design is built (see the milestone plan).

## Testing

Pull requests run `colcon build` and `colcon test` in GitHub Actions. Simulation trials are run
locally in the VM.
