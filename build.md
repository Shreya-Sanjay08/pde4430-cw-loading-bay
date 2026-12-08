# Build plan

Read this file first. It is the single source of truth for what the project is, how it is built and
what the working rules are. `HANDOVER.md` says where the work currently stands.

## 1. The task

PDE4430 Mobile Robotics coursework 2026-27. Design a simple mobile robot (URDF/xacro) that delivers
objects into the loading bay of the supplied `assessment_bay` Gazebo world.

- Robot must fit in a **0.5 m x 0.5 m footprint at spawn** (start pad at (0, -2.6), yaw 1.5708).
- Objects: `large_sphere` (0.6 m, blue), `small_sphere` (0.2 m, red), `cylinder` (0.2 m wide, 0.4 m
  tall, green, tips if pushed above about 0.2 m).
- Bay opening is 1.0 m wide, marked by a yellow floor strip (no collision, camera-visible only).
  An object is delivered when it is fully past the inner edge of the strip and between the bay walls.
- Submission: public GitHub repo (code + README with approach and run instructions) and a
  5-minute narrated video. Deadline **18 Dec 2026**; internal target **13 Dec**.

Marking: Approach 25%, Implementation 25%, Performance 25% (consistency, few corrections),
Documentation 25% (design and architecture, nodes/topics/messages, rqt graph, file and function
descriptions, line comments).

| Grade | Needs |
|---|---|
| Pass | More than one commit; model launches in Gazebo; design can push the large sphere into the bay; shown in video |
| Good | Responds to ROS messages; objects react physically; works for spheres and cylinder; teleop/sensor tools; regular, logically separated commits |
| Excellent | Started autonomous strategies (detect strip, bay walls or objects; or move autonomously); git branches for separate strands of work |

## 2. Hard rules (never break these)

1. No Gazebo ground-truth positions in the robot's own nodes. They may be used only to test and verify
   (`bay_checker`, trial logging). Topics to avoid in robot code: `/world/*/pose/info`,
   `/world/*/dynamic_pose/info`, `/model/<object>/pose`.
2. Objects move by physical contact only. No teleport, set-pose, attach or detach plugins/joints/services.
   `spawn_objects.launch.py` is a reset tool for testing, not part of the solution.
3. Do not edit the `assessment_bay` world or package.
4. Every node we write sets `use_sim_time: True`.
5. Any third-party ROS node we use must be explained in the README: what it is, why, what it gives us.
6. No new feature without the owner's approval first. Stretch features (perception, autonomy,
   SLAM/Nav2) are decided only after the "Good" tier is complete (end of M4).

## 3. Environment

- Ubuntu 24.04 VM, ROS 2 Jazzy, Gazebo Harmonic. In the VM use `render_engine:=ogre` (default of the world launch).
- Workspace: `~/pde4430_ws/src/` containing this repo and the `assessment_bay` package
  (cloned from `https://github.com/sameerkishore/ros2_assessment_world`, package name `assessment_bay`).
- Build: `colcon build --symlink-install`, then `source install/setup.bash`.
- The diff-drive controller in Jazzy takes `geometry_msgs/TwistStamped` on `/cmd_vel`
  (teleop: `--ros-args -p stamped:=true`).

## 4. Packages

| Package | Type | Contents |
|---|---|---|
| `bay_bot_description` | ament_cmake | xacro robot model, RViz config, display launch |
| `bay_bot_bringup` | ament_cmake | launch files (sim + spawn), `ros2_control` and bridge YAML |
| `bay_bot_autonomy` | ament_python | Python nodes: operator tools, later perception and behaviour |

## 5. Design decisions so far

- Differential-drive base, low V-shaped pusher at the front (plate height about 0.15-0.2 m so the
  cylinder is pushed below its centre of mass). Pusher dimensions are xacro properties so they can be tuned.
- Teleop and monitoring tools come before any autonomy.
- Use `ros2_control` diff-drive, `ros_gz_bridge` for clock and sensors.

## 6. Code conventions

- Python: single quotes, max line length 99, imports in alphabetical order (the `ament_flake8` rules).
  Every file starts with a docstring saying what it is; every function has a short docstring.
- Keep code small and readable: plain functions and simple classes, no clever abstractions.
  A node should fit on a screen or two. Comment the non-obvious lines in plain English.
- Pure logic (geometry, colour detection, state transitions) lives in plain functions so it can be unit tested without ROS.
- Units: metres, kilograms, radians. Frames follow REP 103/105.

## 7. Git workflow

- One issue per task, one branch per issue, named `m<milestone>/<short-name>` (e.g. `m1/xacro-base`).
- Commits are small and each does one logical thing. Prefixes: `feat:`, `fix:`, `test:`, `docs:`,
  `ci:`, `chore:`, `refactor:`. Messages say what changed, in plain words.
- Open a PR for every branch with `Closes #<issue>`. CI must be green and the review checklist in
  the PR template ticked before merging.
- Merge with a **merge commit** (not squash) so the logical commit history stays visible. Rebase the
  branch on `main` first if needed.
- Tag the end of each milestone `m0` ... `m9`; tag the submission `v1.0`.
- Commit messages, PRs and issues describe the work only. Do not add co-author trailers or mention tools.
- After each merge, report what is now on `main`.

## 8. Testing

CI (GitHub Actions, `ros:jazzy` container) runs on every PR: `colcon build`, `colcon test`
(flake8, pep257, pytest), and from M1 the model checks (xacro expands, `check_urdf`, every link
has inertial and collision, spawn footprint at most 0.5 m x 0.5 m).

Gazebo end-to-end runs are not possible in CI. They are run in the VM: a trial script (M7) records
success and corrections per object using the `bay_checker` ground truth (testing only).

## 9. Milestones

| # | Milestone | Outcome | Target |
|---|---|---|---|
| M0 | Foundation | Repo, packages, CI, templates, world verified in the VM | 9 Dec |
| M1 | Robot model | xacro robot with V-pusher, valid in RViz, model tests | 9 Dec |
| M2 | Simulation and drive | Spawns on the start pad, drives with `/cmd_vel` through `ros2_control` | 9 Dec |
| M3 | Pusher and manual delivery | All three objects delivered by teleop; pusher tuned (Pass + part of Good) | 10 Dec |
| M4 | Sensors and operator tools | LiDAR, camera, RViz view, monitor node (completes Good) | 10 Dec |
| M5 | Perception | Scope decided after M4 (stretch) | 11 Dec |
| M6 | Autonomy | Scope decided after M4 (stretch) | 12 Dec |
| M7 | Evaluation | Trial runner, results table, tuning | 12 Dec |
| M8 | Documentation and video | README architecture, rqt graph, docstring pass, video | 13 Dec |
| M9 | Final test-run checklist | Clean-clone build, CI green, every requirement ticked, tag `v1.0` | 13 Dec |

Issues live in GitHub, one milestone each. Close issues through PRs.

## 10. Where things stand

See `HANDOVER.md`.
