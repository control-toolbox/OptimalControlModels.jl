# Solutions

A `Solution` holds what a solver, or any other producer, returns for a model: the state,
the control and the variable, the costate and the multipliers of the constraints, the
value of the cost, and the report of the producer. It is checked against the model when
it is built, and read with getters. The conventions are those of the
[specification](spec.md#Solutions).

## Building a solution

The double integrator with an energy cost, from the test problems:

```@example sol
using OptimalControlModels
using OptimalControlModels.TestKit: problem

ocp = build(problem(:double_integrator_energy).pre)
nothing # hide
```

A trajectory is given as a function of the time, or as a pair `(grid, values)`, with one
column of `values` per point of the grid (a vector for a scalar):

```@example sol
grid = range(0, 1; length=11)
X = reduce(hcat, [[-1 + 3t^2 - 2t^3, 6t - 6t^2] for t in grid])
sol = Solution(
    ocp;
    state=(grid, X),
    control=t -> 6 - 12t,
    costate=t -> [12.0, 6 - 12t],
    multipliers=(boundary=(equality=[-12.0, -6.0, 12.0, -6.0],),),
    objective=6.0,
    successful=true,
    status=:first_order,
    iterations=12,
)
```

Every problem is reported at once, in an `InconsistentSolution`:

```@example sol
try
    Solution(ocp; state=t -> [0.0, 0.0, 0.0], control=t -> [0.0, 0.0], objective=0.0,
        successful=true)
catch e
    showerror(stdout, e)
end
```

## Reading a solution

A trajectory is evaluated at a time, on a grid (batched: an `n × N` matrix, a vector when
`n = 1`), or in place:

```@example sol
x = state(sol)
x(0.25), x([0.0, 0.5, 1.0]), control(sol)([0.0, 0.5])
```

Outside ``[t_0, t_f]``, a `DomainError`:

```@example sol
try
    x(1.5)
catch e
    showerror(stdout, e)
end
```

The report of the producer, and the costate:

```@example sol
objective(sol), status(sol), successful(sol), iterations(sol), costate(sol)(0.5),
costate_normalisation(sol)
```

## Multipliers

The multipliers of a block of constraints are `(lower, upper, equality)`, one row per row
of the block, zero where they do not apply; those of one constraint are read by its
label:

```@example sol
multipliers(sol, :boundary)
```

```@example sol
multiplier(sol, :endpoints).equality
```

## Checking a solution

The violation of the constraints is computed by `computed_violation`, on the grid of the
state by default for a constraint of path shape (`constraints_violation(sol)` is the value
reported by the producer):

```@example sol
computed_violation(sol, :endpoints), computed_violation(sol; grid=grid)
```

`TestKit` has exact solutions of some test problems and a checker of the necessary
conditions, which a producer can use to test its own solutions:

```@example sol
using OptimalControlModels.TestKit: exact_solutions, exact_solution, check_solution
exact_solutions()
```

```@example sol
check_solution(sol; grid=grid)
```

The state above is interpolated linearly between the points of the grid, so its
dynamics hold only up to the error of the interpolation, above the tolerance. The exact
solution passes:

```@example sol
check_solution(exact_solution(:double_integrator_energy); grid=grid)
```

The conditions on the costate need the multipliers of the constraints. When those of a kind
are not given, the conditions that depend on them are reported as not checked; when they are
zero, say so with `multipliers=(path=(;),)`:

```@example sol
partial = Solution(
    ocp;
    state=state(exact_solution(:double_integrator_energy)),
    control=t -> 6 - 12t,
    costate=t -> [12.0, 6 - 12t],
    objective=6.0,
    successful=true,
)
check_solution(partial; grid=grid)
```
