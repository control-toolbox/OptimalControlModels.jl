# OptimalControlModels.jl: instructions for Claude Code

jb's general preferences (`jbcaillau/claude`, `PREFERENCES.md`) apply first. This file adds the rules of this project only.

## Source of truth

- `PLAN.md` is the plan. Follow its phases in order (§10), and its strong rules at all times: no dependency on any control-toolbox package; nothing about solving methods, solvers, discretisation, AD or optimisation modellers anywhere in the package; extensibility by new types and methods.
- Decisions taken during the work are added to `PLAN.md` §12, in the PR that applies them.

## Autonomous mode

jb wants the plan run end to end without waiting on him.

1. When a decision is needed, send a push notification and a message to jb with numbered options and the recommended one first, then start a 15-minute watcher (a background `sleep 900` that reports when it ends).
2. If jb has not answered when the watcher ends, proceed with the recommended option and record it (PR description, `PLAN.md` §12 if it is a design decision).
3. The same rule applies to merge goes: open the PR, run the local code review (`/code-review medium <PR>`), apply the findings, wait for green CI, ask for the go, and merge after 15 minutes without an answer.
4. Exception, always wait for jb's explicit answer, however long: anything hard to undo (package registration, tags and releases, repository settings and secrets, force-push, history rewrite, deleting a branch other than a merged PR branch).
5. While waiting for anything, keep working on what does not depend on it (PLAN.md: phase 8 problems alongside phases 2 to 4).

## Workflow

- One branch and one PR per phase (or per coherent part of a phase), merged into `main`.
- CI: GitHub Actions running the tests on Julia 1.10 (LTS) and the current release; docs build with DocumenterVitepress in the OptimalControl.jl style.
- Tests on the cluster run as batch jobs, as in jb's preferences.
- Milestones for an independent Fable review (proposed to jb as a package with its own prompt): end of phase 4 (constraint kinds) and end of phase 9 (before registration).
- Keep the handoff file up to date at every phase boundary.
