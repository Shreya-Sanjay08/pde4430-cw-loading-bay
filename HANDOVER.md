# Handover

Short status note, updated at the end of each milestone (and whenever a long session stops).
Plan and rules are in `build.md`.

## Current state

- Milestone in progress: **M0 Foundation**
- On `main`: initial commit only (README stub, `.gitignore`, `LICENSE`).

## Last completed

- Nothing merged yet beyond the initial commit.

## Next steps

1. Merge the M0 branches in order: project docs, PR/issue templates, package skeletons, CI workflow.
2. Turn on branch protection for `main` (PR required, CI green).
3. Check that the `assessment_bay` world launches in the VM and save a screenshot to `docs/`.

## How to pick the work up

1. Read `build.md`.
2. `git status` and `git log --oneline -10` to see the latest state.
3. `gh issue list --milestone "<current milestone>"` for the open tasks, then take the next one.
4. Branch from `main`, make small commits, open a PR with `Closes #<issue>`.

## Open questions

- None.
