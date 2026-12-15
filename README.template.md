# OptimalControlModels.jl

<img src="docs/src/assets/logo.svg" alt="Logo of OptimalControlModels.jl" width="120" align="right">

The OptimalControlModels.jl package (OCM) is part of the [control-toolbox ecosystem](https://github.com/control-toolbox).

<!-- INCLUDE_BADGES: Documentation, CI, Coverage, Release, License, CodeStyle, Downloads -->

<!-- INCLUDE_ABOUT -->

## Installation

To install OptimalControlModels.jl, open Julia's interactive session (REPL), press <kbd>]</kbd> to use the package mode, then add the package:

```julia
julia> ]
pkg> add OptimalControlModels
```

> [!TIP]
> If you are new to Julia, please follow these [guidelines](https://github.com/orgs/control-toolbox/discussions/64).

> [!NOTE]
> The package requires Julia version 1.10 or later.

## Motivation

OptimalControlModels.jl describes optimal control problems. A problem is written with a functional API, where a pre-model is filled by setters, then built into a model, or almost as on paper with the macro `@def`, which calls the same setters. In both cases, the model is read by getters. A model holds the mathematics of a problem (times, state, control, variable, dynamics, objective, constraints), and nothing about how the problem is solved, so that any optimal control solver or tool can use it. The only package of the ecosystem that it depends on is [CTBase.jl](https://github.com/control-toolbox/CTBase.jl), for the exceptions and the traits. New kinds of constraints, costs, dynamics and arguments are added from outside, by new types and methods.

## Basic usage

Let us describe the energy-optimal double integrator, then read the model:

```julia
using OptimalControlModels

pre = PreModel()
time!(pre; t0=0, tf=1)
state!(pre, 2, "x", ["q", "v"])
control!(pre, 1)
dynamics!(pre, (dx, t, x, u, v) -> (dx[1] = x[2]; dx[2] = u; nothing))
objective!(pre, :min; lagrange=(t, x, u, v) -> u^2 / 2)
constraint!(pre, :boundary; f=(r, x0, xf, v) -> (r[1:2] .= x0; r[3:4] .= xf; nothing),
            lb=[-1, 0, 0, 0], ub=[-1, 0, 0, 0], label=:endpoints)
time_dependence!(pre; autonomous=true)
ocp = build(pre)

state_dimension(ocp), control_dimension(ocp), criterion(ocp)   # (2, 1, :min)
```

The same model can be written as on paper:

```julia
ocp = @def begin
    t ∈ [0, 1], time
    x = (q, v) ∈ R², state
    u ∈ R, control
    x(0) == [-1, 0]
    x(1) == [0, 0]
    ẋ(t) == [v(t), u(t)]
    0.5∫(u(t)^2) → min
end
```

Most of the package can also be used in a program compiled ahead of time with `juliac --trim=safe`: see [Compiled programs](https://control-toolbox.org/OptimalControlModels.jl/stable/compiled).

For more details, see the [documentation](https://control-toolbox.org/OptimalControlModels.jl/stable/): getting started, tutorial, editing and reading models, specification, abstract syntax, developer guide.

## Testing

The tests cover every setter and getter, the text display of a set of test problems, extensions written outside the package, type inference and allocations, and code quality with [Aqua.jl](https://github.com/JuliaTesting/Aqua.jl). Continuous integration runs them on Linux with Julia 1.10 and the current release, and with the oldest versions allowed of the dependencies; it also runs a static analysis with [JET.jl](https://github.com/aviatesk/JET.jl), checks the code style, and sends the code coverage to Codecov. The code and the tests are written with AI assistance.

## Contributing

[issue-url]: https://github.com/control-toolbox/OptimalControlModels.jl/issues
[first-good-issue-url]: https://github.com/control-toolbox/OptimalControlModels.jl/contribute

If you think you found a bug or if you have a feature request / suggestion, feel free to open an [issue][issue-url].
Before opening a pull request, please start an issue or a discussion on the topic.

Contributions are welcomed, check out [how to contribute to a GitHub project](https://docs.github.com/en/get-started/exploring-projects-on-github/contributing-to-a-project). If it is your first contribution, you can also check [this first contribution tutorial](https://github.com/firstcontributions/first-contributions). You can find first good issues (if any 🙂) [here][first-good-issue-url]. You may find other packages to contribute to at the [control-toolbox organization](https://github.com/control-toolbox).

If you want to ask a question, feel free to start a discussion [here](https://github.com/orgs/control-toolbox/discussions). This forum is for general discussion about this repository and the [control-toolbox organization](https://github.com/control-toolbox).

## Developer resources

The code follows the [Blue style](https://github.com/JuliaDiff/BlueStyle), checked by continuous integration; to format it, run `using JuliaFormatter; format(".")` at the root of the repository, with the version of JuliaFormatter given in `.github/workflows/CI.yml`.

## License

The package is under the [MIT license](LICENSE). The logo is derived from the [Julia logo](https://github.com/JuliaLang/julia-logo-graphics), © Stefan Karpinski, with changes, and is under [CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/), as the Julia logo: see the [notice](docs/src/assets/LICENSE-LOGO.txt).
