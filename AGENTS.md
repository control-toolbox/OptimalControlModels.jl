# OptimalControlModels.jl — Agent Navigation Guide

Quick-reference for any agent working on this repository.

---

## Repository Layout

```text
src/              # the package: one submodule per file (src/<Name>.jl); domain submodules in their own folder (src/Quantum/)
test/             # test suite: test_<name>.jl files run by runtests.jl; extensions/ (extensions written outside the package), trim/ (the program compiled by CI), ctmodels/ and ctparser/ (the tests of the legacy packages, rewritten), snapshots/ (display)
docs/             # documentation site (DocumenterVitepress); docs/src-templates/ for pages assembled by make.jl
.ct-conventions/  # ct-conventions, cloned at the pinned tag (git-ignored)
.ct-agents/       # ct-agents, cloned at the pinned tag (git-ignored)
```

---

## Conventions

The coding conventions live in
[ct-conventions](https://github.com/control-toolbox/ct-conventions), pinned below to a
SemVer release tag (`vX.Y.Z`). Read them from a local clone in `.ct-conventions/`
(git-ignored, not a submodule). If it is missing, or `git -C .ct-conventions describe --tags`
is not the pinned tag, (re)create it:

```bash
rm -rf .ct-conventions
git -c advice.detachedHead=false clone --quiet --depth 1 --branch v0.15.0 https://github.com/control-toolbox/ct-conventions.git .ct-conventions
```

**Pinned version: ct-conventions v0.15.0.** Cite rules by identifier (`MOD3`, `TST1`), and
state the version you applied in plans and reports.

Read in this order:

| File | Content |
| :--- | :--- |
| [`rules/general.md`](.ct-conventions/rules/general.md) | Rules that hold everywhere — **always read** |
| [`README.md`](.ct-conventions/README.md) | Index of the rule files, one per area (`MOD`, `TYP`, `DIM`, `EXC`, `PERF`, `DOC`, `TST`, `SITE`, `CHG`, `REL`) |
| [`method.md`](.ct-conventions/method.md) | How to work: tests, coverage, docs build, output capture |
| [`plan-template.md`](.ct-conventions/plan-template.md) | Template for a substantial piece of work |

How agents behave on these repositories is described in
[ct-agents](https://github.com/control-toolbox/ct-agents).

---

## What this package is

- **It describes optimal control problems, and nothing else.** No solver, discretisation,
  automatic differentiation or optimisation modeller appears anywhere in the package. The
  specification page of the documentation (`docs/src/spec.md`) is the reference for the
  description of problems: arguments, callback shapes, setters, getters, errors.
- **CTBase is the only control-toolbox package it depends on**, for the exceptions and the
  traits of the time, the control and the variable. Where a rule of ct-conventions assumes
  something else of CTBase (its API reference generator, its test runner), OCM has its own equivalent, listed under "Standing deviations".
- **It is a user-facing package** (`MOD8`): `using OptimalControlModels` exports the user
  API; the developer API (extension interfaces) is public but not exported, declared with
  `Compat.@compat public` (Julia 1.10 compatible); the rest is internal.
- **It is extended by new types and methods**: constraint kinds, cost terms, dynamics forms,
  arguments, display hooks (developer guide). **Domain submodules** (`src/Quantum/`, and
  others to come) add a new kind of problem: state, model type, `@def` statements. They use
  only the public API and the domain interface (see "Adding a domain submodule" below).

---

## Key Conventions

- **English everywhere** — code, docs, commits, issues, PRs (`GEN1`).
- **User-facing exports** — the package exports its user API; internals stay qualified (`MOD8`, `MOD9`).
- **Qualified imports** — `using Pkg: Pkg`, never bare `using Pkg`; `import` is never used (`MOD3`, `MOD4`).
- **Fake types at module top-level** — never inside test functions (`TST3`).
- **Structured errors** — the typed exceptions of CTBase, and `InconsistentModel` and `InconsistentSolution` (subtypes of its `CTException`), picked by the choice rule (`EXC1`); `build` and `@def` report every problem at once. An optional field left out is `nothing`, never `""`.
- **No string on the path of a kernel** — the exceptions of CTBase hold a `String`: a function that a GPU kernel may call throws a `DimensionMismatch` with a `LazyString` instead.
- **Type stability enforced** — the functions assembled from a model are `@inferred`-clean and allocation-free, verified with JET (`TYP8`, `PERF1`–`PERF5`).
- **Static reading** — what a consumer reads from a built model, a solution or a trajectory compiles with `juliac --trim=safe` on the current release of Julia, error paths included, or is listed in the documentation as dynamic, with the static way to do the same thing. `test/trim/consumer.jl` says what is covered: a new getter is added to it in the same pull request. The design of OCM is never changed for the compiler.
- **1-D is a scalar** — a one-dimensional state/control/variable is a `Number` (`DIM1`).
- **Plan before code** — a local agent proposes a plan ([`plan-template.md`](.ct-conventions/plan-template.md)) and waits for confirmation before working on code. The process for remote agents is still to be defined.
- **Docstrings last** — written once the implementation is stable (`DOC1`–`DOC8`).
- **The human merges** — an agent never merges a pull request, except a release PR in `autonomous` mode, and then only with `release.jl merge`. The team's own sessions follow `CLAUDE.md`, which adds the rules of the team.

### Standing deviations

Each is deliberate; do not "fix" it without asking.

| Rule | In OCM | Why |
| :--- | :--- | :--- |
| `EXC1` | two exceptions of its own, `InconsistentModel` and `InconsistentSolution`; a `DimensionMismatch` in the functions that a GPU kernel may call | every problem found is in the field `issues`; the exceptions of CTBase hold a `String`, which a kernel cannot build |
| `SITE1`, `SITE2`, `SITE10` | the API page is generated by `docs/make.jl` itself | the generator of CTBase is not adopted |
| `PERF3`, `PERF6` | JET runs as a separate CI job (`test/jet.jl`), not in the test suite | JET's versions follow Julia's minor versions, and the matrix includes Julia 1.10 |
| `PERF5` | allocations are checked with `@allocated` after a warm-up, not `@ballocated` | deterministic, and no BenchmarkTools dependency |
| type names | `quModel` (lowercase prefix) | consistency with quOC.jl |
| `MOD5` | in a domain submodule, the names of an internal module of the core are qualified or listed, never brought by a bare `using ..M` | the guard test of the domain interface reads them from the source |

### Not yet aligned

Known gaps, to be closed in their own pull requests. Follow the rule in new code; do not
mix a realignment into an unrelated change.

- One folder per submodule (`MOD1`, `MOD2`), qualified sibling imports (`MOD5`, `MOD6`).
- The dotted `using OptimalControlModels.Sub: …` of the tests and docs (`MOD4`).
- The test file template and the `test/suite/` layout (`TST1`).
- CI on the CTActions callers.

---

## Adding a domain submodule

- Read the chapter "Adding a domain submodule" of the developer guide
  (`docs/src-templates/developer.md`) and start from `test/domains/MatrixDomain.jl`.
- Use the public API and the names of `OptimalControlModels.DOMAIN_INTERFACE` only (hooks:
  add methods; helpers: call). From an internal module (`Syntax`, `Resolution`,
  `Definitions`, `Abstract`), qualify the names (`using ..Resolution: Resolution`, then
  `Resolution.resolve`) or list them (`using ..Resolution: resolve`), never a bare
  `using ..Resolution` or an alias with `as`: the guard test (`test/test_meta.jl`) reads
  these lines (a standing deviation of `MOD5`, above).
- A change to the domain interface (a name added, renamed or removed) is a change of the
  same pull request to `DOMAIN_INTERFACE`, to the domain submodules of the repository, to
  `CHANGELOG.md` and to `BREAKING.md` (with the code to change).

---

## Recurring tasks

How a recurring task is done lives in [ct-agents](https://github.com/control-toolbox/ct-agents),
pinned below to a SemVer release tag (`vX.Y.Z`). Read it from a local clone in `.ct-agents/`
(git-ignored, not a submodule). If it is missing, or `git -C .ct-agents describe --tags` is
not the pinned tag, (re)create it:

```bash
rm -rf .ct-agents
git -c advice.detachedHead=false clone --quiet --depth 1 --branch v0.5.0 https://github.com/control-toolbox/ct-agents.git .ct-agents
```

**Pinned version: ct-agents v0.5.0.** State it, with the ct-conventions version, in
plans and reports.

- **Release.** When asked, in any language, to prepare a release, follow
  [`recipes/release.md`](.ct-agents/recipes/release.md) (rules `REL1`–`REL7`). Stable or
  beta is the human's choice: if the request does not say, ask; never infer it. State in
  the proposal the versions you apply: ct-agents, ct-conventions, and the commit of the
  CTActions clone `release.jl` runs from.
