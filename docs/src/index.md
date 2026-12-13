```@raw html
---
layout: home

hero:
  name: OptimalControlModels.jl
  text: Describing optimal control problems in Julia
  tagline: A functional API and an abstract syntax to write, edit and read the mathematics of an optimal control problem, for any solver or tool.
  image:
    src: /logo.svg
    alt: Logo of OptimalControlModels.jl
  actions:
    - theme: brand
      text: Get started
      link: /getting-started
    - theme: alt
      text: Abstract syntax
      link: /abstract
    - theme: alt
      text: Specification
      link: /spec
    - theme: alt
      text: GitHub
      link: https://github.com/control-toolbox/OptimalControlModels.jl

features:
  - title: Mathematics only
    details: A model stores functions, dimensions, bounds, times, names and labels, and nothing about how the problem is solved.
  - title: Editable
    details: A mutable pre-model is built into an immutable, type-stable model, which can be reopened and edited.
  - title: As on paper
    details: The macro @def reads the statements of a problem, and @update adds, replaces or removes some of them.
  - title: Extensible
    details: New arguments, constraint kinds, cost terms and dynamics forms are new types and methods.
---
```

## Installation

```julia
using Pkg
Pkg.add("OptimalControlModels")
```

## Status

Version 0.1. Start with
[Getting started](getting-started.md), then the [tutorial](tutorial.md); the
[specification](spec.md) describes every convention and rule of the functional API, and
[Abstract syntax](abstract.md) those of `@def` and `@update`.

## Logo

The logo of OptimalControlModels.jl is derived from the
[Julia logo](https://github.com/JuliaLang/julia-logo-graphics), © Stefan Karpinski, with
changes, and is under the same licence,
[CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/). The package itself is
under the MIT license.
