# OptimalControlModels.jl

[![CI](https://github.com/control-toolbox/OptimalControlModels.jl/actions/workflows/CI.yml/badge.svg?branch=main)](https://github.com/control-toolbox/OptimalControlModels.jl/actions/workflows/CI.yml)

OptimalControlModels.jl (OCM) describes optimal control problems through a functional API (`PreModel` → setters → `build` → model → getters). A model holds the mathematics of a problem, and nothing about how it is solved, so that any optimal control solver or tool can use it.

The package is under development: see the specification (`docs/src/spec.md`), the plan (`PLAN.md`) and the development notes (`dev-note.md`).

Julia 1.10 or later.
