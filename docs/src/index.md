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
    link: /reading
  - title: Editable
    details: A mutable pre-model is built into an immutable, type-stable model, which can be reopened and edited.
    link: /editing
  - title: As on paper
    details: The macro @def reads the statements of a problem, and @update adds, replaces or removes some of them.
    link: /abstract
  - title: Quantum control
    details: Gates and state transfers on spins and other multi-level systems. The Hamiltonian is written as a sum of local terms, with the same @def.
    link: /quantum-tutorial
  - title: Solutions
    details: What a solver returns is checked against the model and read with getters, the costate and the multipliers included.
    link: /solutions
  - title: Ready for juliac
    details: Most of the package can be used in a small executable, compiled ahead of time with juliac --trim=safe, to read and evaluate models and solutions.
    link: /compiled
  - title: Extensible
    details: New arguments, constraint kinds, cost terms and dynamics forms are new types and methods.
    link: /developer
---
```

## Installation

```julia
using Pkg
Pkg.add("OptimalControlModels")
```

## Where to go next

Start with [Getting started](getting-started.md), then the [tutorial](tutorial.md); the
[specification](spec.md) describes every convention and rule of the functional API, and
[Abstract syntax](abstract.md) those of `@def` and `@update`. For quantum control, see the
[tutorial on quantum models](quantum-tutorial.md) and their [specification](quantum.md). To make
an executable with `juliac`, see [Compiled programs](compiled.md).
