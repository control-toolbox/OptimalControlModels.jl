# Compiled programs

Julia 1.12 and later can compile a program ahead of time, with only the code that it needs:
`juliac --trim=safe`, from the package [JuliaC](https://github.com/JuliaLang/JuliaC.jl). The
compiler then has to know the type of every object, and refuses a program where it does not.

What is *read* from a model, a solution or a trajectory can be used in such a program. The
current release of Julia is the one that is checked: the file
[`test/trim/consumer.jl`](https://github.com/control-toolbox/OptimalControlModels.jl/blob/main/test/trim/consumer.jl)
is compiled by the continuous integration, and is an example of all that follows.

## The model is a constant

Describe the problem at the top level of the program, in a constant. It is then built when the
program is compiled, and `@def`, `@update`, `rebuild` and the setters can all be used:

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
    umax = parse(Float64, args[1])
    ocp = with_bounds(OCP, :u_box; lb=-umax, ub=umax)
    dx = zeros(2)
    dynamics(ocp)(dx, 0.0, [0.0, 0.5], umax, nothing)
    println(Core.stdout, dx[2])
    return 0
end
```

```bash
juliac --output-exe double_integrator --trim=safe --experimental program.jl
```

Print on `Core.stdout`, whose type is known to the compiler, and not on `stdout`.

## What changes when the program runs

| To do | Static way |
|:------|:-----------|
| other bounds | [`with_bounds`](@ref) |
| other fixed times | [`with_times`](@ref) |
| functions with other parameters | `map_functions(w, ocp)`, where `w` gives a function of a known type |
| a solution | `Solution(ocp; …)`, with trajectories given as functions or as pairs `(grid, values)` |
| a trajectory made by hand | `SampledTrajectory{(2,)}(grid, values)`, with the size of its values |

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
| `@def`, `@update`, `rebuild`, `update_constraint` when the program runs | a constant, then `with_bounds`, `with_times`, `map_functions` |
| `constraint(ocp, label)`, `constraint_function(ocp, label)` | `constraint_bounds(ocp, label)` and `constraint_rows(ocp, label)`; the function of all the constraints of a kind, `constraint_block(ocp, kind).f!` |
| `computed_violation(sol, label)` | `computed_violation(sol)`, for all the constraints |
| `hamiltonian_term(qu, label).coefficient`, `operators(qu)` | `hamiltonian_matrix(qu, t, u, v)`, or the dynamics |
| a label or a kind read when the program runs, where the result depends on it: `constraint_block(ocp, kind)`, `multipliers(sol, kind)` | a constant: `constraint_block(ocp, :path)` |
| the display of a model on several lines, in Unicode or LaTeX | `string(ocp)`, or the getters |
