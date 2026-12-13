# OptimalControlModels.jl: instructions for Claude Code

@AGENTS.md

jb's general preferences (`jbcaillau/claude`, `PREFERENCES.md`) apply first. This file adds the rules of this project only.

## Source of truth

- The plans and logs of the development are private since 2026-12-09 (jb): `docs/PLAN.md`, `docs/PLAN-abstract.md`, `docs/legacy.md` and `docs/dev-note.md` of the team's private companion repository (see the project memory), never in this repository. Below, `PLAN.md` and `legacy.md` mean those files.
- `PLAN.md` is the plan. Follow its phases in order (§10), and its strong rules at all times: no dependency on any control-toolbox package except CTBase (its exceptions and traits, since v0.3.0); nothing about solving methods, solvers, discretisation, AD or optimisation modellers anywhere in the package; extensibility by new types and methods.
- **OCM leads, the rest adapts (jb, 2026-12-06).** OCM does what is right for OCM (for example dimension-1 arguments passed as scalars), even where CTModels or CTParser differ: they will be updated and partly replaced by OCM. Any adaptation needed to integrate OCM with OptimalControl.jl is done in the OptimalControl.jl / control-toolbox hierarchy, never in OCM, so that OCM stays clean and solver agnostic. Never bend OCM to match an existing control-toolbox convention.
- `legacy.md` lists every difference with CTModels in the description of problems, with its reason (jb, 2026-12-06). A change that adds, removes or alters one updates it at the same time. A feature of CTModels is never kept for legacy reasons alone.
- The development notes log everything discussed during development, dated, newest first: decisions that make the plan more precise or deviate from it (with reason and rejected option), questions to jb and the answers (or the recommended option taken after 15 minutes), findings worth keeping. An entry that changes the plan also updates `PLAN.md` at the same time, with a pointer to the entry.

## Autonomous mode

jb wants the plan run end to end without waiting on him.

1. When a decision is needed, send a push notification and a message to jb with numbered options and the recommended one first, then start a 15-minute watcher (a background `sleep 900` that reports when it ends).
2. If jb has not answered when the watcher ends, proceed with the recommended option and record it in the development notes and in the PR description.
3. The same rule applies to merge goes: open the PR, run the local code review (`/code-review medium <PR>`), apply the findings, wait for green CI, ask for the go, and merge after 15 minutes without an answer.
4. Exception, always wait for jb's explicit answer, however long: anything hard to undo (package registration, tags and releases, repository settings and secrets, force-push, history rewrite, deleting a branch other than a merged PR branch).
5. While waiting for anything, keep working on what does not depend on it (PLAN.md: phase 8 problems alongside phases 2 to 4).

## Workflow

- One branch and one PR per phase (or per coherent part of a phase), merged into `main`.
- CI: GitHub Actions running the tests on Julia 1.10 (LTS) and the current release; docs build with DocumenterVitepress in the OptimalControl.jl style.
- Tests on the cluster run as batch jobs, as in jb's preferences.
- Independent Fable review (proposed to jb as a package with its own prompt): a single one before registration of v0.1.0, covering the whole package (it replaced the two milestone reviews of phases 4 and 9, see the development notes, 2026-12-06).
- Keep the handoff file up to date at every phase boundary.
