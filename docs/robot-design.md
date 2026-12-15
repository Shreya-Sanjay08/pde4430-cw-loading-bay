# Robot design

The robot is described in `bay_bot_description/urdf/bay_bot.urdf.xacro`. All lengths are metres.

## Layout

| Part | Size | Why |
|------|------|-----|
| Chassis | 0.30 long, 0.26 wide, 0.10 tall box, 3 kg, underside 0.03 m above the floor | Simple box, easy to give an inertia. The gap stops the body dragging on the floor |
| Drive wheels | radius 0.05, width 0.03, one each side | Differential drive: turn by spinning the wheels at different speeds |
| Caster | sphere, radius 0.025, at the back, no friction | Third contact point so the robot stays level |
| Pusher | two plates, 0.28 long, 0.18 tall, 50 degrees from forward, friction 1.0 | V shape guides a round object towards the middle instead of letting it slide off |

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
