# Handover

Short status note, updated at the end of each milestone (and whenever a long session stops).
Plan and rules are in `build.md`.

## Current state

- Milestone in progress: **M0 Foundation** (4 of 6 issues done)
- On `main`: README, `build.md`, this note, PR and issue templates, the three package
  skeletons (`bay_bot_description`, `bay_bot_bringup`, `bay_bot_autonomy`) and the CI workflow.
- CI (`build-and-test`) builds all three packages and runs 11 tests; it is green on `main`.

## Last completed

- PRs #49 (docs), #50 (templates), #52 (CI workflow) and #51 (package skeletons) merged.

## Next steps

1. Turn on branch protection for `main` in the repository settings: require a pull request and
   the `build-and-test` check (issue #5).
2. Check that the `assessment_bay` world launches in the VM and save a screenshot to `docs/`
   (issue #6).
3. Tag `m0`, then start M1 (robot model).

## How to pick the work up

1. Read `build.md`.
2. `git status` and `git log --oneline -10` to see the latest state.
3. List the open issues of the current milestone, then take the next one.
4. Branch from `main`, make small commits, open a PR with `Closes #<issue>`.

## Open questions

- None.
