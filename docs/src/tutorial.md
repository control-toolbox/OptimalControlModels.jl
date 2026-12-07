# Tutorial

This page goes through each setter on three problems: the double integrator in minimum
time (free final time), a problem without control, and a problem with partial
dynamics. The rules of each setter are in the [specification](spec.md#Setters).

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
constraint!(pre, :boundary; f=(r, x0, xf, v) -> (r[1:2] .= x0; r[3:4] .= xf; nothing),
            lb=[-1, 0, 0, 0], ub=[-1, 0, 0, 0])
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
constraint!(pre, :boundary; f=(r, x0, xf, v) -> (r[1] = x0; nothing), lb=1, ub=1)
time_dependence!(pre; autonomous=true)
ocp = build(pre)
```

```@example tour
is_control_free(ocp), control_dimension(ocp)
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
dynamics!(pre, 1:2, (dx, t, x, u, v) -> (dx[1] = x[2]; dx[2] = u[1]; nothing))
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
