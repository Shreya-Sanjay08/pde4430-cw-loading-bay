# Handover

Short status note, updated at the end of each milestone (and whenever a long session stops).
Plan and rules are in `build.md`.

## Current state

- Milestone in progress: **M1 Robot model** (M0 Foundation complete, tagged `m0`)
- On `main`: README, `build.md`, this note, PR and issue templates, the three package
  skeletons (`bay_bot_description`, `bay_bot_bringup`, `bay_bot_autonomy`) and the CI workflow.
- CI (`build-and-test`) builds all three packages and runs 11 tests; it is green on `main`.
- Branch protection is on for `main` (PR required, `build-and-test` must pass).
- The `assessment_bay` world was checked in the VM; screenshot in `docs/world-check.png`.

## Last completed

- M0: docs, templates, package skeletons, CI, branch protection and the world check in the VM.

## Next steps

1. M1: robot model in `bay_bot_description` (chassis, wheels, caster, V-pusher, RViz display, model tests).
2. Before M2 the VM needs the `ros2_control` packages (`ros-jazzy-ros2-control`, `ros-jazzy-ros2-controllers`, `ros-jazzy-gz-ros2-control`).

## How to pick the work up

1. Read `build.md`.
2. `git status` and `git log --oneline -10` to see the latest state.
3. List the open issues of the current milestone, then take the next one.
4. Branch from `main`, make small commits, open a PR with `Closes #<issue>`.

## Open questions

- None.
