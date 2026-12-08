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

Instructions for launching the simulation and driving the robot are added as each part is built.

## Approach and architecture

To be written as the design is built (see the milestone plan).

## Testing

Pull requests run `colcon build` and `colcon test` in GitHub Actions. Simulation trials are run
locally in the VM.
