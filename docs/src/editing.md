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
dynamics!(pre, (dx, t, x, u, v) -> (dx[1] = x[2]; dx[2] = 2u; nothing); replace=true)
```

Changing a dimension is allowed; what depends on it is checked again by `build` and
`validate`.

```@example edit
state!(pre, 3; replace=true)
validate(pre)
```

## Constraints on a pre-model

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
