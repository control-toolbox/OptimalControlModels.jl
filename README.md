# OptimalControlModels.jl

[![CI](https://github.com/control-toolbox/OptimalControlModels.jl/actions/workflows/CI.yml/badge.svg?branch=main)](https://github.com/control-toolbox/OptimalControlModels.jl/actions/workflows/CI.yml)
[![Docs](https://img.shields.io/badge/docs-stable-blue.svg)](https://control-toolbox.org/OptimalControlModels.jl/stable/)

OptimalControlModels.jl (OCM) describes optimal control problems through a functional API (`PreModel` → setters → `build` → model → getters). A model holds the mathematics of a problem, and nothing about how it is solved, so that any optimal control solver or tool can use it.

## Installation

```julia
using Pkg
Pkg.add("OptimalControlModels")
```

## Documentation

The [documentation](https://control-toolbox.org/OptimalControlModels.jl/stable/) has a getting-started page, a tutorial, the pages on editing and reading models, the specification and the developer guide. The plan (`PLAN.md`) and the development notes (`dev-note.md`) record how the package was designed.

Julia 1.10 or later.
