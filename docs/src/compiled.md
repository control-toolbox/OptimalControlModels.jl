# Compiled programs

**Most of OptimalControlModels can be used in a program compiled ahead of time** with
`juliac --trim=safe`, from the package [JuliaC](https://github.com/JuliaLang/JuliaC.jl). The
result is a small executable with only the code that it needs, which starts at once. It needs
Julia 1.12 or later; the current release of Julia is the one that is checked.

| Ready | Not ready, see [What is dynamic](@ref) |
|:------|:---------------------------------------|
| to read a model, and to call its dynamics, costs and constraints | to define a problem while the program runs (it is defined when the program is compiled) |
| to change its bounds and its times | to ask for the function or the multiplier of one constraint by its label |
| to create a solution, to check it and to read it | the display of a model on several lines |
| to catch an error and to print its text | to compare two models |
| the same for a quantum model | |

The compiler has to know the type of every object, and refuses a program where it does not:
this is the reason of the second column, where a static way to do the same thing is given.

## An example

Install the command `juliac` once, and add its folder, `~/.julia/bin`, to the `PATH`:

```julia-repl
pkg> app add JuliaC
```

In a project that has OptimalControlModels in its `Project.toml`, write the file `program.jl`:

```julia
using OptimalControlModels

const OCP = @def begin
    t ∈ [0, 1], time
    x ∈ R², state
    u ∈ R, control
    ẋ(t) == [x₂(t), u(t)]
    -1 ≤ u(t) ≤ 1, (u_box)
    x(0) == [0, 0]
    x(1) == [1, 0]
    ∫(u(t)^2) → min
end

function @main(args::Vector{String})::Cint
    # the bound on the control is read on the command line
    umax = parse(Float64, args[1])
    ocp = with_bounds(OCP, :u_box; lb=-umax, ub=umax)

    # a value of the dynamics
    dx = zeros(2)
    dynamics(ocp)(dx, 0.0, [0.0, 0.5], umax, nothing)
    println(Core.stdout, "dynamics: ", dx[1], " ", dx[2])

    # a solution, checked against the problem, then read
    grid = [0.0, 0.5, 1.0]
    sol = Solution(ocp;
        state=(grid, [0.0 0.5 1.0; 0.0 1.5 0.0]),
        control=(grid, [6.0, 0.0, -6.0]),
        objective=12.0,
        successful=true,
    )
    println(Core.stdout, "state at 0.25: ", state(sol)(0.25)[1])
    println(Core.stdout, "violation: ", computed_violation(sol))
    return 0
end
```

Compile it, then run it:

```bash
juliac --project . --output-exe double_integrator --trim=safe --experimental program.jl
./double_integrator 8.0
```

```text
dynamics: 0.5 8.0
state at 0.25: 0.25
violation: 0.0
```

The compilation takes about a minute, and gives a file of about 6 MB that runs in a few
hundredths of a second, against about two seconds for `julia program.jl 8.0`. Three things
make this program static:

1. **The problem is a constant, at the top level.** It is built when the program is compiled,
   and `@def`, `@update`, `rebuild` and the setters can all be used there.
2. **What changes when the program runs goes through a function made for it**, here
   `with_bounds`, which keeps the type of the model.
3. **The program prints on `Core.stdout`**, whose type is known to the compiler, and not on
   `stdout`.

The executable uses the libraries of the Julia that compiled it. To run it on another machine,
add `--bundle build` to the command: the folder `build` then has the program and these
libraries.

A longer example is
[`test/trim/consumer.jl`](https://github.com/control-toolbox/OptimalControlModels.jl/blob/main/test/trim/consumer.jl),
which the continuous integration compiles: it reads models, solutions and a quantum model.

## What changes when the program runs

| To do | Static way |
|:------|:-----------|
| other bounds | [`with_bounds`](@ref) |
| other fixed times | [`with_times`](@ref) |
| functions with other parameters | `OptimalControlModels.map_functions(w, ocp)`, where `w` gives a function of a known type |
| a solution | `Solution(ocp; …)`, with trajectories given as functions or as pairs `(grid, values)` |
| a trajectory made by hand | `OptimalControlModels.SampledTrajectory{(2,)}(grid, values)`, with the size of its values |

`with_bounds` is static for the constraints of OptimalControlModels, and for those of kind
`:input` and `:static` of a quantum model; the bounds of a constraint of kind `:point` are
changed with `update_constraint`, which is dynamic. `with_times` is static for all these kinds. A
model that has a constraint of a kind added by an extension is built again by `with_times`, which
is dynamic.

An error is caught as usual. Find its type with `isa` before its text is read:

```julia
try
    with_bounds(OCP, :u_box; lb=[1, 2])
catch e
    e isa IncorrectArgument && println(Core.stdout, e.msg)
end
```

## What is dynamic

The compiler refuses what follows in a compiled program. At the top level, when the program is
compiled, all of it can be used.

| Dynamic | Static way |
|:--------|:-----------|
| `@def`, `@update`, `rebuild`, `update_constraint` when the program runs | a constant, then the functions of the table above |
| `constraint(ocp, label)` | `constraint_bounds(ocp, label)` and `constraint_rows(ocp, label)` |
| `constraint_function(ocp, label)` | for the kinds `:path`, `:boundary`, `:input` and `:static`, the function of all the constraints of the kind, `constraint_block(ocp, :path).f!`; for a box, `component_indices(constraint_block(ocp, :state))`; for the kind `:point`, `block_function(constraint_block(qu, :point), :label)` |
| `multiplier(sol, label)` | `multipliers(sol, :path)`, at the rows given by `constraint_rows(ocp, label)` |
| `hamiltonian_term(qu, label).coefficient`, `operators(qu)` | `hamiltonian_matrix(qu, t, u, v)`, or the dynamics |
| a label or a kind read when the program runs, where the result depends on it: `constraint_block(ocp, kind)`, `multipliers(sol, kind)` | a constant: `constraint_block(ocp, :path)` |
| the display of a model on several lines, in Unicode or LaTeX | `string(ocp)`, or the getters |
| `ocp1 == ocp2`, `hash(ocp)` | the getters, for what has to be compared |
| `expression(ocp)` | none |
| `OptimalControlModels.dynamics_parts(ocp)`, the parts of the dynamics one by one | `dynamics(ocp)`, all of them |
| `PreModel(ocp)` | `with_bounds` and `with_times` |
| `computed_violation` for a model with a constraint of a kind added by an extension | none |

A warning or a message of the logging system (`@warn`, `@info`) is not refused, but **prints
nothing** in a compiled program: the compiler removes it.
