# Tutorial

This page goes through each setter on three problems: the double integrator in minimum
time (free final time), a problem without control, and a problem with partial
dynamics. Each of them is then written with the [abstract syntax](abstract.md), as is the
last problem, the Goddard rocket. The rules of each setter are in the
[specification](spec.md#Setters).

## Minimum time: free final time

The final time is free, so it is a component of the variable ``v``: declare the variable
first, then give its index to `time!`.

```@example tour
using OptimalControlModels

pre = PreModel()
variable!(pre, 1, "tf")
time!(pre; t0=0, indf=1)
state!(pre, 2)
control!(pre, 1)
nothing # hide
```

The dynamics is an in-place function of `(dx, t, x, u, v)`, the Mayer cost a function of
`(x0, xf, v)` returning a number. With ``q = 1``, `v` is a scalar.

```@example tour
dynamics!(pre, (dx, t, x, u, v) -> (dx[1] = x[2]; dx[2] = u; nothing))
objective!(pre, :min; mayer=(x0, xf, v) -> v)
nothing # hide
```

Constraints are declared one by one, with a kind, bounds and an optional label. Box
constraints bound components of an argument; nonlinear constraints bound the value of a
function, here of endpoint shape.

```@example tour
constraint!(
    pre, :boundary;
    f=(r, x0, xf, v) -> (r[1:2] .= x0; r[3:4] .= xf; nothing),
    lb=[-1, 0, 0, 0], ub=[-1, 0, 0, 0],
)
constraint!(pre, :control; lb=-1, ub=1, label=:u_box)
constraint!(pre, :variable; lb=0.05)
time_dependence!(pre; autonomous=true)
ocp = build(pre)
```

```@example tour
has_free_final_time(ocp), final_time_index(ocp), final_time(ocp, 2.0)
```

```@example tour
control_constraints_box(ocp)
```

With the abstract syntax, the final time is the variable itself, and the kinds of the
constraints, the shapes of the functions and the time dependence are found from the
statements:

```@example tour
@def begin
    tf ∈ R, variable
    t ∈ [0, tf], time
    x ∈ R², state
    u ∈ R, control
    x(0) == [-1, 0]
    x(tf) == [0, 0]
    -1 ≤ u(t) ≤ 1, u_box
    tf ≥ 0.05
    ẋ(t) == [x₂(t), u(t)]
    tf → min
end
```

## A problem without control

A problem without control does not call `control!`. Its callbacks receive `u = nothing`,
and the control getters return `0`, `""` and `String[]`.

```@example tour
pre = PreModel()
variable!(pre, 1, "a")
time!(pre; t0=0, tf=1)
state!(pre, 1)
dynamics!(pre, (dx, t, x, u, v) -> (dx[1] = v * x; nothing))
objective!(pre, :min; mayer=(x0, xf, v) -> (xf - 2)^2)
constraint!(
    pre, :boundary; f=(r, x0, xf, v) -> (r[1] = x0; nothing), lb=1, ub=1,
)
time_dependence!(pre; autonomous=true)
ocp = build(pre)
```

```@example tour
is_control_free(ocp), control_dimension(ocp)
```

With the abstract syntax, there is no statement for the control:

```@example tour
@def begin
    a ∈ R, variable
    t ∈ [0, 1], time
    x ∈ R, state
    x(0) == 1
    ẋ(t) == a * x(t)
    (x(1) - 2)^2 → min
end
```

## Partial dynamics, merged boxes

The dynamics can be given piece by piece on sets of rows (`1`, `1:2`, `[1, 3]`); the pieces must cover `1:n`.
Box constraints on the same component are merged at `build`: the bounds are intersected,
a warning is issued, and both labels are kept.

```@example tour
pre = PreModel()
time!(pre; t0=0, tf=1)
state!(pre, 3)
control!(pre, 2)
dynamics!(
    pre, 1:2, (dx, t, x, u, v) -> (dx[1] = x[2]; dx[2] = u[1]; nothing),
)
dynamics!(pre, 3, (dx, t, x, u, v) -> (dx[1] = u[2]; nothing))
objective!(pre, :min; lagrange=(t, x, u, v) -> sum(abs2, u))
constraint!(pre, :state; lb=[-10, -10, -10], ub=[10, 10, 10], label=:x_box)
constraint!(pre, :state; rg=2, lb=-1, label=:v_min)
time_dependence!(pre; autonomous=true)
ocp = build(pre)
```

```@example tour
blk = state_constraints_box(ocp)
lower_bounds(blk), row_labels(blk)
```

```@example tour
dynamics_parts(ocp)
```

With the abstract syntax, the rows are written in the derivative, and the boxes are merged
in the same way:

```@example tour
@def begin
    t ∈ [0, 1], time
    x ∈ R³, state
    u ∈ R², control
    [-10, -10, -10] ≤ x(t) ≤ [10, 10, 10], x_box
    x₂(t) ≥ -1, v_min
    ∂(x[1:2])(t) == [x₂(t), u₁(t)]
    ∂(x₃)(t) == u₂(t)
    ∫(u₁(t)^2 + u₂(t)^2) → min
end
```

## The Goddard rocket, with the abstract syntax

The altitude ``r``, the speed ``v`` and the mass ``m`` of a rocket are controlled by its
thrust ``u``, and the final altitude is maximised. The functions and the constants are
ordinary Julia, defined outside the block, and aliases shorten the formulas.

```@example tour
const Cd, β, Tmax, b, vmax, mf = 310, 500, 3.5, 2, 0.1, 0.6
drag(r, v) = Cd * v^2 * exp(-β * (r - 1))

goddard = @def begin
    tf ∈ R, variable
    t ∈ [0, tf], time
    x = (r, v, m) ∈ R³, state
    u ∈ R, control

    D = drag(r(t), v(t))
    T = Tmax * u(t)

    x(0) == [1, 0, 1], initial
    m(tf) == mf, final_mass
    0 ≤ u(t) ≤ 1, thrust
    0 ≤ v(t) ≤ vmax, speed
    r(t) ≥ 1
    tf ≥ 0, duration

    ∂(r)(t) == v(t)
    ∂(v)(t) == (T - D) / m(t) - 1 / r(t)^2
    ∂(m)(t) == -b * T

    r(tf) → max
end
```

The kind of each constraint is found from its formula. A variant of the problem is an
update, here a final time constrained to 0.2 and no limit on the speed:

```@example tour
@update goddard begin
    speed, remove
    tf == 0.2, duration, replace
end
```

The two styles can be mixed: `PreModel(goddard)` is an ordinary pre-model, for the setters
as for `@update!`.

## Checking before building

`validate` returns every problem of a pre-model at once, without building; `build`
throws them together in one `InconsistentModel`.

```@example tour
pre = PreModel()
state!(pre, 2)
dynamics!(pre, 1, (dx, t, x, u, v) -> nothing)
validate(pre)
```

## Checking the callbacks

`build` and `validate` check the declarations; they never call the callbacks. The
checker `TestKit.check_conventions` calls every function of a built model once, at a
sample point following the conventions of the specification, and reports a callback
that throws, leaves rows of its buffer unwritten, or returns a cost that is not a number.
An empty vector means that nothing was found.

```@example tour
OptimalControlModels.TestKit.check_conventions(ocp)
```

How a consumer reads a model (callbacks, times, blocks) is on the page
[Reading a model](reading.md).
