# Editing models

A `PreModel` can be edited at any time; a `Model` is never mutated, and editing it
returns a new model.

```@example edit
using OptimalControlModels
using OptimalControlModels.TestKit: problem

ocp = build(problem(:double_integrator_time).pre)
```

## Reopening

`PreModel(ocp)` gives back the declarations of a model, and building it again gives an
equal model.

```@example edit
pre = PreModel(ocp)
build(pre) == ocp
```

## Replacing a declaration

A second call of a setter is an error, which protects against accidental overwrites;
`replace=true` replaces the declaration.

```@example edit
try
    dynamics!(pre, (dx, t, x, u, v) -> nothing)
catch e
    e
end
```

```@example edit
dynamics!(
    pre, (dx, t, x, u, v) -> (dx[1] = x[2]; dx[2] = 2u; nothing);
    replace=true,
)
```

Changing a dimension is allowed; the declarations that depend on it are checked again by
`build` and `validate`. Here a box constraint on the second component of the state no
longer fits a state of dimension 1:

```@example edit
constraint!(pre, :state; rg=2, lb=-1, ub=1, label=:v_box)
state!(pre, 1; replace=true)
validate(pre)
```

`build` then throws an `InconsistentModel` listing every issue:

```@example edit
try
    build(pre)
catch e
    e
end
```

Callbacks are never called by `build`: a dynamics written for a state of dimension 2
still builds after the state becomes of dimension 3, and leaves the third row of its
buffer unwritten; the boundary function, written for two components, now fails on three. `TestKit.check_conventions` calls every function of a model once, at a
sample point, and reports such problems.

```@example edit
pre = PreModel(ocp)
state!(pre, 3; replace=true)
OptimalControlModels.TestKit.check_conventions(build(pre))
```

## Constraints on a pre-model

Labels are kept by every edit. A default label (`:state_1`, `:path_2`, …) takes the
smallest free index, so after `remove_constraint!(pre, :state_1)` the next default label
of a state box is `:state_1` again: give explicit labels to the constraints that code
refers to. `update_constraint!` changes the keywords of a constraint, not its label or
its kind; the bounds go with `rg`, so a new range of another length comes with its
bounds.

```@example edit
pre = PreModel(ocp)
constraint!(pre, :state; rg=2, lb=-1, ub=1, label=:v_box)
update_constraint!(pre, :control_1; lb=-2)
remove_constraint!(pre, :variable_1)
build(pre)
```

## Constraints on a built model

`add_constraint`, `remove_constraint` and `update_constraint` return a new model;
`rebuild` applies any edit to the reopened pre-model.

```@example edit
ocp2 = add_constraint(ocp, :state; rg=2, lb=-1, ub=1, label=:v_box)
dim_state_constraints_box(ocp2), dim_state_constraints_box(ocp)
```

```@example edit
ocp3 = rebuild(ocp) do pre
    objective!(pre, :min; mayer=(x0, xf, v) -> 2v, replace=true)
    remove_constraint!(pre, :control_1)
end
```

When only numbers change, `with_bounds` and `with_times` do the same without reopening the
model, and keep its type. They are faster, and can be used in a program compiled with
`juliac --trim=safe`:

```@example edit
ocp4 = with_bounds(ocp, :control_1; lb=-2, ub=2)
typeof(ocp4) == typeof(ocp), ocp4 == update_constraint(ocp, :control_1; lb=-2, ub=2)
```

`with_times(ocp; t0, tf)` changes the fixed times; a free time is a component of the
variable, with bounds.

`OptimalControlModels.map_functions(w, ocp)` returns a new model with each callback `f`
(dynamics, cost terms, constraints) replaced by `w(f)`, for instance to wrap them all:

```@example edit
using OptimalControlModels: map_functions
ocp5 = map_functions(f -> (args...) -> f(args...), ocp)
mayer(ocp5)(0.0, 1.0, 2.0) == mayer(ocp)(0.0, 1.0, 2.0)
```

## With the abstract syntax

`@update ocp` and `@update! pre` apply statements of the [abstract syntax](abstract.md) to
a model or to a pre-model, whatever the way it was written:

```@example edit
@update ocp begin
    u(t) ≤ 0.5, control_1, replace
    boundary_1, remove
end
```

See [Updates](abstract.md#Updates).
