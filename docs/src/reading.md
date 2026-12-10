# Reading a model

This page is for the other half of the audience: code that receives a `Model` and reads
it, a transcription for a solver for instance. Everything is read with getters; the
fields of a model, of a pre-model and of a block are internal. A model written with the
[abstract syntax](abstract.md) is read in the same way: its functions follow the same
conventions.

## A problem to read

A non-autonomous problem with a maximisation and a free final time:

```@example read
using OptimalControlModels

pre = PreModel()
variable!(pre, 1, "tf")
time!(pre; t0=0, indf=1)
state!(pre, 1, "x")
control!(pre, 2, "u", ["u₁", "u₂"])
dynamics!(pre, (dx, t, x, u, v) -> (dx[1] = t * x + u[1] - u[2]; nothing))
objective!(pre, :max; mayer=(x0, xf, v) -> xf - v,
           lagrange=(t, x, u, v) -> -(u[1]^2 + u[2]^2))
constraint!(
    pre, :boundary;
    f=(r, x0, xf, v) -> (r[1] = x0; nothing), lb=1, ub=1, label=:x0,
)
constraint!(pre, :control; lb=[0, 0], ub=[1, 1], label=:u_box)
constraint!(pre, :variable; lb=0.5, ub=2, label=:tf_box)
time_dependence!(pre; autonomous=false)
ocp = build(pre)
```

## Calling the callbacks

Callbacks follow the conventions of the [specification](spec.md#Callback-shapes):
an argument of dimension 1 is a scalar, a larger one a vector, an absent one `nothing`.
Here the state and the variable are scalars and the control is a vector:

```@example read
f! = dynamics(ocp)
dx = zeros(state_dimension(ocp))
f!(dx, 0.5, 2.0, [0.3, 0.1], 1.5)
dx
```

```@example read
criterion(ocp), mayer(ocp)(1.0, 2.0, 1.5),
lagrange(ocp)(0.5, 2.0, [0.3, 0.1], 1.5)
```

The dimensions are type parameters of the arguments, so `state_dimension(ocp)` and the
other dimension getters are compile-time constants. Code that builds the arguments of a
callback from flat vectors, a scalar when the dimension is 1, is type-stable inside a
function that takes the model as an argument (and so is specialised on its type), where
the dimensions are constants; at top level, as below, or with a dimension stored as a
runtime value, it is not.

```@example read
arg(X, d) = d == 0 ? nothing : d == 1 ? X[1] : X
x, u, v = [2.0], [0.3, 0.1], [1.5]
f!(dx, 0.5, arg(x, state_dimension(ocp)), arg(u, control_dimension(ocp)),
   arg(v, variable_dimension(ocp)))
dx
```

## Times

A free time is a component of the variable; its value needs the value of the variable.

```@example read
has_free_final_time(ocp), final_time_index(ocp), final_time(ocp, 1.5)
```

## Constraints

Constraints come in blocks, one per kind present. A block is read with accessors:
bounds, rows, labels, and the function of a nonlinear block or the components of a box
block. A row with equal lower and upper bounds is an equality.

```@example read
constraint_kinds(ocp)
```

```@example read
b = control_constraints_box(ocp)
lower_bounds(b), upper_bounds(b), component_indices(b), rows(b, :u_box)
```

```@example read
c = boundary_constraints_nl(ocp)
val = zeros(dimension(c))
block_function(c)(val, 1.0, 2.0, 1.5)
val, lower_bounds(c) .== upper_bounds(c)
```

One constraint is read by its label, whatever its kind:

```@example read
l = first(constraint_labels(ocp))
constraint_rows(ocp, l), constraint_bounds(ocp, l)
```

`constraint_function(ocp, l)` is the constraint as a function that returns its value.

The element type of the bounds is that of the values declared (promoted to a float type),
so it may differ from one block to another. The getters of an absent kind return a block
of dimension 0, so that every model is read the same way:

```@example read
dim_path_constraints_nl(ocp), dimension(path_constraints_nl(ocp))
```

## The statements

A model written with the abstract syntax also keeps its statements. They are there for
people and for tools that show a problem; the functions and the blocks above are what a
consumer computes with.

```@example read
ocp2 = @def begin
    t ∈ [0, 1], time
    x ∈ R, state
    u ∈ R, control
    x(0) == 1, start
    ẋ(t) == -x(t) + u(t)
    ∫(x(t)^2 + u(t)^2) → min
end
expression(ocp2)
```

`has_abstract_definition(ocp)` tells whether a model has a definition, and
`OptimalControlModels.statements(ocp)` returns one record per statement (see
[Definition](abstract.md#Definition)). `expression` returns `nothing` for a model written
with the functional API:

```@example read
has_abstract_definition(ocp2), has_abstract_definition(ocp),
expression(ocp)
```

## Before trusting a model

`build` checks the declarations, not the callbacks: it never calls them.
`TestKit.check_conventions` calls every function of a model once at a sample point and
reports a callback that throws, leaves rows of its buffer unwritten, or returns a cost
that is not a number:

```@example read
OptimalControlModels.TestKit.check_conventions(ocp)
```

A model may also hold members added by extensions (constraint kinds, cost terms,
dynamics forms, arguments) that a consumer written for the reference API does not know,
and that the reference getters do not see: a model whose constraints are all of an
extension kind has every `dim_*` equal to 0. A consumer states what it handles and
checks the model first ([consumer contract](spec.md#Consumer-contract)):
`check_supported(ocp)` throws an `IncorrectArgument` listing the members outside the
reference API, and its keywords `kinds`, `terms`, `dynamics`, `arguments` state
what the consumer handles; each keyword replaces the reference API for its family (splat
`OptimalControlModels.REFERENCE_KINDS` to add to it). `unsupported_members` returns the
same list without throwing:

```@example read
unsupported_members(ocp), unsupported_members(ocp; kinds=(:path,))
```
