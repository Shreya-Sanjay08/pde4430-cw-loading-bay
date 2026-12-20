# Robot design

The robot is described in `bay_bot_description/urdf/bay_bot.urdf.xacro`. All lengths are metres.

## Layout

| Part | Size | Why |
|------|------|-----|
| Chassis | 0.30 long, 0.26 wide, 0.10 tall box, 3 kg, underside 0.03 m above the floor | Simple box, easy to give an inertia. The gap stops the body dragging on the floor |
| Drive wheels | radius 0.05, width 0.03, one each side | Differential drive: turn by spinning the wheels at different speeds |
| Caster | sphere, radius 0.025, at the back, no friction | Third contact point so the robot stays level |
| Pusher arms | two hinged plates, 0.40 long, 0.18 tall, friction 1.0. Folded flat at spawn, deployed 20 degrees from forward | The folded arms keep the robot inside 0.5 x 0.5 m. The deployed V cups a round object and keeps it centred while it is pushed |

## Frames

- `base_footprint`: on the floor under the robot.
- `base_link`: the chassis centre, one wheel radius above `base_footprint`.
- x points forward, y left, z up (REP 103).

## Limits we designed to

- The whole robot must fit in a 0.5 x 0.5 m box at spawn. It is about 0.49 m long and 0.44 m wide
  (the width is tight, so the model test fails if it is made wider).
- The pusher top is 0.19 m, below 0.2 m, so it hits the cylinder (0.4 m tall) low down and does not tip it.
- The values are `xacro:property` lines at the top of the file, so M3 tuning only changes numbers.

## How it is checked

- `bay_bot_description/test/test_model.py` runs in CI.
- `ros2 launch bay_bot_description display.launch.py` shows the model in RViz with wheel sliders.

## LiDAR

A 2D LiDAR (`lidar_link`) sits on a short mast at the back of the chassis, 0.25 m above
the floor, so the pusher arms (0.19 m tall) do not block it. It takes 360 samples per
turn at 10 Hz, range 0.12 to 8 m. Gazebo publishes it as `/scan` and `bridge.yaml` copies
it to ROS 2 as `sensor_msgs/LaserScan` in frame `lidar_link`. At this height it sees
walls, obstacles, the large sphere and the cylinder, but passes over the small sphere.

## Camera

A small RGB camera (`camera_link`) sits at the front of the chassis between the pusher
arms, 0.12 m above the floor, looking forward along x. Image size is 320 x 240 at 10 Hz
with a horizontal view of 1.2 rad (about 69 degrees). Gazebo publishes it as
`/camera/image_raw` and `bridge.yaml` copies it to ROS 2 as `sensor_msgs/Image`. It sees
all three objects, including the small red sphere that the LiDAR passes over.
