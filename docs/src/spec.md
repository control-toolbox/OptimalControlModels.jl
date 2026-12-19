# Specification

This page is the specification of OptimalControlModels.jl (OCM). It fixes the problem
class, the data model, the setters and their rules, the editing operations, the getters,
the errors and the public API. The implementation follows it; a change of design is
recorded here.

OCM *describes* optimal control problems: a model holds the mathematics of a problem
(functions, dimensions, bounds, times, names and labels) and nothing else. A
[solution](#Solutions) of a model holds its trajectories and multipliers, with the
status reported by whoever produced it, to which OCM attaches no meaning. Nothing in the
package refers to how a problem is solved.

## Problem class

A model describes the problem of minimising (or maximising) the Bolza cost

```math
g\bigl(x(t_0), x(t_f), v\bigr) + \int_{t_0}^{t_f} f^0\bigl(t, x(t), u(t), v\bigr)\,\mathrm{d}t
```

over the state ``x : [t_0, t_f] \to \mathbf{R}^n``, the control
``u : [t_0, t_f] \to \mathbf{R}^m`` and the variable ``v \in \mathbf{R}^q``, subject to
the dynamics

```math
x'(t) = f\bigl(t, x(t), u(t), v\bigr), \quad t \in [t_0, t_f],
```

the nonlinear path and boundary constraints

```math
c_l \le c\bigl(t, x(t), u(t), v\bigr) \le c_u, \qquad
b_l \le b\bigl(x(t_0), x(t_f), v\bigr) \le b_u,
```

and box constraints on components of the state, of the control and of the variable,

```math
x_l \le x_{I}(t) \le x_u, \qquad u_l \le u_{J}(t) \le u_u, \qquad v_l \le v_{K} \le v_u,
```

where ``I``, ``J`` and ``K`` are sets of component indices. Each initial or final time
is either fixed or free; a free time is a component of ``v``. The control and the
variable are optional; the Mayer term ``g`` and the Lagrange integrand ``f^0`` are each
optional, but at least one of them is present. Bounds may be infinite, and a constraint
whose lower and upper bounds are equal is an equality.

## Conventions

### Arguments

The problem is written with the following arguments.

| Argument | Setter | Dimension | Default name | When absent | Trait |
| :--- | :--- | :--- | :--- | :--- | :--- |
| time ``t`` | `time!` | 1 | `"t"` | always present | `TimeDependence`: `Autonomous`, `NonAutonomous` |
| state ``x`` | `state!` | ``n \ge 1`` | `"x"` | required | none |
| control ``u`` | `control!` (optional) | ``m \ge 1`` | `"u"` | `nothing` | `ControlDependence`: `WithControl`, `ControlFree` |
| variable ``v`` | `variable!` (optional) | ``q \ge 1`` | `"v"` | `nothing` | `VariableDependence`: `WithVariable`, `NoVariable` |
| parameter ``\lambda`` (not in v0.1) | `parameter!` | ``r \ge 1`` | `"λ"` | slot absent | `ParameterDependence`: `WithParameter`, `NoParameter` |

Each argument is an object of a subtype of `AbstractArgument`, with a name, component
names and a dimension. Absence of the control or of the variable is declared by not
calling its setter; there is no argument of dimension zero.

### Callback shapes

Every function stored in a model has one of two shapes.

1. **Path shape**, `(t, x, u, v)`: the dynamics, the Lagrange integrand and the path
   constraints.
2. **Endpoint shape**, `(x0, xf, v)`: the Mayer cost and the boundary constraints.

The base slots are always passed, in this order, whatever the problem: an absent control
is passed as `u = nothing`, an absent variable as `v = nothing`, and the time `t` is
passed to autonomous problems too. A callback of a control-free problem thus has the
signature `(t, x, ::Nothing, v)`, and it may simply ignore its third argument.

**Scalars and vectors.** An argument of dimension 1 is passed as a scalar (a `Real`),
an argument of dimension greater than 1 as an `AbstractVector`. So a problem with
``n = 1`` receives a scalar `x` (and scalars `x0`, `xf`), and a problem with ``q = 1``
a scalar `v`. In-place buffers are always vectors, of any dimension, including 1.

**In-place and out-of-place.** Functions with a vector value are in place; functions
with a scalar value return it.

| Function | Signature | Value |
| :--- | :--- | :--- |
| dynamics ``f`` | `f!(dx, t, x, u, v)` | writes ``f(t, x, u, v)`` into `dx`, of length ``n`` |
| partial dynamics on rows `rg` | `f!(dx, t, x, u, v)` | writes the rows `rg` of ``f`` into `dx`, of length `length(rg)` |
| Lagrange integrand ``f^0`` | `f0(t, x, u, v)` | returns a scalar |
| Mayer cost ``g`` | `g(x0, xf, v)` | returns a scalar |
| path constraint ``c`` | `c!(val, t, x, u, v)` | writes into `val`, of length the dimension of the constraint |
| boundary constraint ``b`` | `b!(val, x0, xf, v)` | writes into `val`, of length the dimension of the constraint |

A callback returns `nothing` when it is in place; its return value is ignored. Buffers
passed to a callback may be views.

**Extension arguments.** Arguments added later (the parameter ``\lambda`` first) come
after `v`, and only when declared: after `parameter!(pre, r)`, the shapes become
`(t, x, u, v, λ)` and `(x0, xf, v, λ)`. Problems without them, and their callbacks, are
unaffected, because the slot does not exist.

### Names

Names are given as `String` or `Symbol` and stored as `String`. The default component
names of an argument of name `"x"` and dimension ``n`` are `["x"]` when ``n = 1`` and
`["x₁", …, "xₙ"]` otherwise (subscript digits).

The time name, the argument names and all component names of a problem are pairwise
distinct, with one exception: the single component of an argument of dimension 1 may
carry the name of the argument itself. The names of the time points (`t0` and `tf`,
see [Times](#Times)) are not in this set, so that a variable may be named `tf`. A setter
checks a new name against the names already declared; `build` checks the whole set.

### Numbers

Bounds are given as
a number (for a constraint of dimension 1) or a vector of numbers, and stored as vectors
of floating-point numbers (the `float` of their promoted element type). Infinite bounds
are allowed; a missing lower bound means ``-\infty``, a missing upper bound ``+\infty``.

## Pre-model and setters

A problem is written on a `PreModel`, which is mutable, then frozen by `build` into a
`Model`, which is immutable.

```julia
pre = PreModel()
variable!(pre, 1)                               # v = tf
time!(pre; t0=0, indf=1)                        # free final time
state!(pre, 2, "x", ["q", "p"])
control!(pre, 1)
dynamics!(pre, (dx, t, x, u, v) -> (dx[1] = x[2]; dx[2] = u; nothing))
objective!(pre, :min; mayer=(x0, xf, v) -> v)
constraint!(
    pre, :boundary;
    f=(val, x0, xf, v) -> (val .= [x0; xf]; nothing),
    lb=[-1, 0, 0, 0], ub=[-1, 0, 0, 0], label=:endpoints,
)
constraint!(pre, :control; lb=-1, ub=1, label=:u_box)
time_dependence!(pre; autonomous=true)
ocp = build(pre)
```

### Setters

| Setter | Declares | Requires first |
| :--- | :--- | :--- |
| `time!(pre; t0, tf, ind0, indf, time_name="t")` | initial and final times | `variable!` when `ind0` or `indf` is given |
| `time_point!(pre, name; t)` or `time_point!(pre, name; ind)` | an interior time point, fixed (inside ``[t_0, t_f]`` when both are fixed) or free (its own component of ``v``) | `time!`, and `variable!` when `ind` is given |
| `state!(pre, n, name="x", components)` | state | none |
| `control!(pre, m, name="u", components)` | control | none |
| `variable!(pre, q, name="v", components)` | variable | none |
| `dynamics!(pre, f!)` | full dynamics | none |
| `dynamics!(pre, rg, f!)`, `dynamics!(pre, i, f!)` | dynamics on rows `rg`, a range or a vector of rows (or `i:i`) | `state!` |
| `objective!(pre, criterion=:min; mayer, lagrange)` | objective | none |
| `constraint!(pre, kind; rg, f, lb, ub, label, codim_f)` | one constraint | depends on the kind (below) |
| `time_dependence!(pre; autonomous)` | time dependence | none |

The rules are the following.

1. **Once only.** Each setter except `constraint!` and the partial forms of
   `dynamics!` is called once on a fresh pre-model; `time_point!` and `argument!` are
   called once per name or key. A second call throws a
   `PreconditionError`, unless it is given the keyword `replace=true`, which replaces
   the previous declaration. This protects against accidental overwrites.
2. **Times.** `time!` takes exactly one of `t0` (a fixed initial time) and `ind0` (the
   index in ``v`` of a free initial time), and exactly one of `tf` and `indf`.
   Indices lie in `1:q`, and `ind0 ≠ indf` when both times are free. When both times
   are fixed, `t0 < tf`, and they are promoted to one floating-point type.
3. **Dimensions and names.** `n`, `m` and `q` are at least 1; `components` is a vector or
   a tuple of names, of length equal to the dimension (a single string is rejected).
   Names (of the time, the arguments, their components, the time points) are not empty.
   Callbacks are functions: a number, an array, a string or a symbol given in place of
   a callback is rejected.
4. **Dynamics.** Full dynamics and partial dynamics exclude each other. The pieces of a
   partial definition have nonempty sets of distinct rows in `1:n` (`1:2`, `1:2:5`,
   `[1, 3]`), written in the order given, that do not overlap; at `build`
   they must cover `1:n`. `dynamics!(pre, i, f!)` is `dynamics!(pre, i:i, f!)`: the
   buffer is a vector of length 1. With `replace=true`, the full form replaces all
   dynamics; a partial form replaces the piece on the same rows, and drops the full
   dynamics, the pieces it overlaps and the pieces outside `1:n` (left by a change of
   dimension), so that a partial definition can always be repaired.
5. **Objective.** `criterion` is `:min` or `:max` (`:MIN` and `:MAX` are accepted, and
   stored in lower case). At least one of `mayer` and
   `lagrange` is given; both give a Bolza cost.
6. **Time dependence.** `time_dependence!` must be called before `build`; there is no
   default, so that an autonomous problem is never declared non-autonomous by omission,
   or the converse ([D2](#Decisions)). It is not needed when the functions come from
   statements, which show whether they contain the time ([Updates](abstract.md#Updates)).
7. **Checks.** A setter checks only what it receives, against what is already declared:
   for example `dynamics!(pre, 2:3, f!)` checks that `2:3` lies in `1:n` for the current
   ``n``. Global consistency (dynamics covering `1:n` after a change of ``n``, free-time
   indices after a change of ``q``, the ranges of box constraints, names) is checked by
   `build` and by `validate`.

The order of the setters is free, except for the requirements of the table above: a
setter that needs a dimension to check its input requires the argument that carries it.

### Constraints

`constraint!(pre, kind; rg, f, lb, ub, label, codim_f)` declares one constraint of kind
`kind`, a `Symbol` (or a string). The kinds of v0.1 are the following.

| Kind | Form | Keywords | Requires first |
| :--- | :--- | :--- | :--- |
| `:state` | box ``l \le x_{rg} \le u`` | `rg` (default `1:n`), `lb`, `ub` | `state!` |
| `:control` | box ``l \le u_{rg} \le u`` | `rg` (default `1:m`), `lb`, `ub` | `control!` |
| `:variable` | box ``l \le v_{rg} \le u`` | `rg` (default `1:q`), `lb`, `ub` | `variable!` |
| `:path` | ``l \le c(t, x, u, v) \le u``, path shape | `f`, `lb`, `ub`, `codim_f` | none |
| `:boundary` | ``l \le b(x_0, x_f, v) \le u``, endpoint shape | `f`, `lb`, `ub`, `codim_f` | none |

1. **Bounds.** At least one of `lb` and `ub` is given; the other defaults to an
   infinite bound. Both have the dimension of the constraint, and `lb ≤ ub`
   componentwise; `lb = +Inf` and `ub = -Inf` are rejected, and so is a constraint with
   no finite bound. The bounds are stored as floats of the type of the values (promoted).
   A constraint with `lb == ub` is an equality.
2. **Box constraints.** `rg` is an integer, a range or a vector of distinct integers
   (`[3, 1]`, with the bounds in this order) inside the dimension of the argument; the dimension of the constraint is `length(rg)`. `f` and `codim_f`
   are not accepted.
3. **Nonlinear constraints.** `f` is required and `rg` is not accepted. The dimension of
   the constraint is the length of the bounds; `codim_f`, when given, must be equal to
   it.
4. **Labels.** `label` is a `Symbol` (or a string), unique among the constraints of the
   pre-model. By
   default, the label is `Symbol(kind, "_", k)` with the smallest integer `k ≥ 1` that
   gives a free label (`:state_1`, `:path_2`, …).
5. **Unknown kinds.** A kind with no registered implementation throws an
   `IncorrectArgument` that names the kinds of the package; an extension can add others.
6. **Merging of box constraints.** Several box constraints of the same kind may bound the
   same component. At `build`, their bounds are intersected and a warning is issued
   (`build(pre; warn=false)` silences it; the editing functions on models, which rebuild,
   warn only of the merges that the model did not have); every declaring label is kept, as an alias of the merged row.
   In a solution, the labels share the multiplier of the merged row ([Multipliers](#Multipliers)). Constraints that are not boxes are never merged.
   `rows(block, label)` follows the order of the declaration of the label. An empty
   intersection (a lower bound above an upper bound) is an inconsistency of the model.

### Abstract definition

A pre-model without definition holds an `EmptyDefinition`. A problem written with the
[abstract syntax](abstract.md) holds a `StatementDefinition`, which knows what each
statement declared: the getters and `build` drop what no longer holds
(`current_definition`). Another parser that targets the functional API stores its own
`d::AbstractDefinition` with `OptimalControlModels.definition!(pre, d)`, a function of the
developer API, public and not exported, called once as the setters are
(`replace=true` to replace). OCM treats such a definition as opaque: it stores, returns and
displays it, and never interprets it.

## Build and validation

`build(pre)` returns a `Model`. It checks the global consistency of the pre-model and
reports every problem at once, in a single `InconsistentModel` exception. The checks are:

1. `time!`, `state!`, `dynamics!`, `objective!` and, unless it is inferred from
   statements, `time_dependence!` have been called;
2. the pieces of a partial dynamics tile `1:n`;
3. the free-time indices lie in `1:q`, and a variable is declared when a time is free;
   two free times do not share an index;
4. the interior time points that are fixed lie in ``[t_0, t_f]`` when both are fixed;
5. the ranges and bound dimensions of the box constraints fit the current dimensions;
6. the requirements of each constraint kind hold, and one kind symbol is not used by two
   kind types;
7. the merged box constraints are not empty;
8. the issues of each kind (`kind_issues`), in particular those of the kinds of
   extensions;
9. names are pairwise distinct (see [Names](#Names));
10. the functions made from statements read arguments that are still there, with the
    dimensions for which they were written.

Callbacks are not called: their signatures and the size of what they write are not
checked by `build` (see `TestKit.check_conventions`).

`validate(pre)` runs the same checks without building and returns the vector of issues
found (empty when the pre-model is consistent). Each issue has a message
`msg`, a `suggestion` and a `context`.

A built model is type-stable: the trait values are type parameters of `Model`, so the
predicates are resolved at compile time, and the constraints are stored as a
`NamedTuple` of blocks keyed by kind, holding only the kinds present. The assembled
functions (the dynamics from its pieces, the stacked nonlinear constraints of a kind) do
not allocate when called.

A model keeps the declarations it was built from, so that reopening it loses nothing
(see below).

## Editing models

1. **Reopening.** `PreModel(ocp)` returns a pre-model holding the declarations of `ocp`,
   and `build(PreModel(ocp)) == ocp`. Two models are equal when their declarations are
   equal, functions being compared by identity (`===`).
2. **Replacing.** On a pre-model, a setter called with `replace=true` replaces the
   corresponding declaration. Changing a dimension is allowed; what depends on it is
   checked again at `build`.
3. **Constraints on a pre-model.** `constraint!` adds a constraint,
   `remove_constraint!(pre, label)` removes one, and
   `update_constraint!(pre, label; lb, ub, f, rg)` changes the given fields of one in
   place, with the checks of `constraint!`; a bound left out is kept, unless it is
   infinite (a one-sided constraint), in which case it follows the new dimension. An unknown label throws a
   `PreconditionError`.
4. **Built models.** A `Model` is never mutated. `add_constraint(ocp, kind; kw...)`,
   `remove_constraint(ocp, label)` and `update_constraint(ocp, label; kw...)` return a
   new model (reopen, edit, build). More generally, `rebuild(f, ocp)` applies `f` to
   `PreModel(ocp)` and builds the result:

   ```julia
   ocp2 = rebuild(ocp) do pre
       dynamics!(pre, g!; replace=true)
       remove_constraint!(pre, :u_box)
   end
   ```

   When only numbers change, `with_bounds(ocp, label; lb, ub)` gives the model with other
   bounds for a constraint, and `with_times(ocp; t0, tf)` the model with other fixed times:
   the same problem as `update_constraint`, or `time!` through `rebuild`, without reopening
   the model. Its type does not change, the numbers are converted to the types of the
   model, and the compiler knows the type of the result. A bound or a time left out is
   kept. Neither changes the number of rows, the components or the function of a
   constraint, the interior times, or the initial state stored in a quantum model. A free
   time is a component of the variable: giving it is a `PreconditionError`. The bounds of
   the kinds of constraints of an extension, and of the point constraints of a quantum
   model, are changed with `update_constraint` (a `NotImplemented` says so). A model with
   the definition of another parser, or with a kind of an extension for `with_times`, is
   reopened and built again, with the same result.

   A transformation of all the callbacks is written with `map_functions(w, ocp)`
   (`map_functions!(w, pre)` on a pre-model), which replaces each callback `f` of the
   dynamics, of the cost terms and of the constraint declarations by `w(f)`, without
   listing these families: each of them, including those of an extension, has a method
   of the hook `map_functions(w, x)` (see the kind interface below). The abstract
   definition is kept.
5. **Removing optional parts.** `remove_control!(pre)`, `remove_variable!(pre)`,
   `remove_time_point!(pre, name)` and `remove_argument!(pre, key)` remove a declaration;
   what depends on it is checked again at `build`. `copy(pre)` is a pre-model sharing no
   mutable state with `pre`.
6. **Reading a pre-model.** The fields of `PreModel` are internal. A pre-model is read
   with the getters of a model of the same names, which return `nothing` for what is not
   declared: `times`, `time_name`, `state`, `control`, `variable`,
   `extension_arguments`, `time_points`, `time_point(pre, name)`,
   `dynamics_declaration`, `objective`, `time_dependence`, `definition`,
   `constraint_labels`, `constraint(pre, label)` (a copy), `expression`,
   `state_dimension`, and `argument(pre, key)`, `is_declared(pre, what)`.
   `control_dimension` and `variable_dimension` are 0 without control or variable, as for
   a model. `has_default_label(pre, label)` is also defined.
7. **Extension arguments and members.** `argument!(pre, key, a; replace)` declares an
   extension argument (a new subtype of `AbstractArgument`) with the checks of the
   setters; `dynamics!(pre, d::AbstractDynamics)` and
   `objective!(pre, criterion, terms::AbstractObjectiveTerm...)` declare a dynamics form
   or cost terms given as objects, for those of extensions.

## Getters

OCM owns its getters as generic functions; other packages add methods to them for their
own objects rather than defining functions with the same names. Every getter below takes
a `Model`.

### Arguments

| Getter | Value |
| :--- | :--- |
| `arguments(ocp)` | the declared arguments, in callback order |
| `argument(ocp, key)` | the argument `key` (`:time`, `:state`, `:control`, `:variable`, or an extension key), `nothing` when absent (public, not exported) |
| `extension_arguments(ocp)` | the extension arguments, a `NamedTuple` by key, in order of declaration |
| `time_name(ocp)` | the name of the time |
| `state(ocp)`, `control(ocp)`, `variable(ocp)` | the argument objects (`nothing` when absent) |
| `state_dimension`, `state_name`, `state_components` | ``n``, name, component names |
| `control_dimension`, `control_name`, `control_components` | ``m``, name, component names; `0`, `""`, `String[]` when absent |
| `variable_dimension`, `variable_name`, `variable_components` | ``q``, name, component names; `0`, `""`, `String[]` when absent |
| `name(a)`, `dimension(a)`, `components(a)` | the same for an argument object `a`; the dimension is a type parameter of the state, control and variable (`StateArgument{N}`), so the dimension getters are compile-time constants, and the components are an immutable tuple |

### Times

The initial and final times are the first two entries of a registry of named time points,
`times(ocp)`. Interior time points, fixed or free, are added to it by `time_point!` and
referred to by name by constraints or cost terms of extensions (the developer guide
builds interior-point constraints this way).

| Getter | Value |
| :--- | :--- |
| `times(ocp)` | the time-point registry |
| `initial_time(ocp)`, `final_time(ocp)` | the time when it is fixed (a `PreconditionError` when it is free) |
| `initial_time(ocp, v)`, `final_time(ocp, v)` | the time for the variable value `v`, fixed or free |
| `initial_time_name(ocp)`, `final_time_name(ocp)` | `"t0"` and `"tf"` (fixed names, reserved for these two points) |
| `has_fixed_initial_time`, `has_free_initial_time`, `has_fixed_final_time`, `has_free_final_time` | predicates |
| `initial_time_index(ocp)`, `final_time_index(ocp)` | the index in ``v`` of a free time (a `PreconditionError` when it is fixed) |
| `time_points(ocp)` | all time points, a tuple: initial and final first, then the interior ones |
| `time_point(ocp, name)` | the time point named `name`; type-stable for a constant symbol |

### Dynamics

| Getter | Value |
| :--- | :--- |
| `dynamics(ocp)` | the in-place function `f!(dx, t, x, u, v)` on `1:n`, assembled from the pieces of a partial definition |
| `dynamics_parts(ocp)` | the pieces, as a vector of `rg => f!` pairs (`[1:n => f!]` for full dynamics) |

### Objective

| Getter | Value |
| :--- | :--- |
| `objective(ocp)` | the objective object |
| `criterion(ocp)` | `:min` or `:max` |
| `mayer(ocp)`, `lagrange(ocp)` | the functions (a `PreconditionError` when absent) |
| `has_mayer_cost(ocp)`, `has_lagrange_cost(ocp)` | predicates |

### Constraints

A constraint block gathers the constraints of one kind. Its fields are internal; it is
read with accessors: `lower_bounds(b)` and `upper_bounds(b)` (a row with equal bounds is
an equality), `dimension(b)`, `row_labels(b)` (for each row, the labels that declare
it), `rows(b, label)`; a nonlinear block also has `block_function(b)`, a stacked
in-place function with the callback shape of its kind, and a box block
`component_indices(b)`, the components of its rows, sorted. The vectors returned are the
block's own and are not to be mutated. A block of an extension kind has the fields `lb`,
`ub`, `labels`, `rows` and `kind`, or adds methods of these accessors and of
`block_kind`.

| Getter | Value |
| :--- | :--- |
| `constraints(ocp)` | the `NamedTuple` of blocks, keyed by kind |
| `constraint_kinds(ocp)` | the kinds present |
| `has_constraints(ocp, kind)` | whether a kind is present |
| `constraint_block(ocp, kind)` | the block of a kind (an empty block of dimension 0 when absent) |
| `dim_constraints(ocp, kind)` | its dimension (0 when absent) |
| `constraint(ocp, label)` | the declaration of a label: kind, bounds, and `f` or `rg` |
| `constraint_labels(ocp)` | all labels, in declaration order |
| `constraint_rows(ocp, label)` | `(kind, indices)`: the components bounded, in the order declared, for a box; the rows in the block of the kind otherwise |
| `constraint_bounds(ocp, label)` | `(lb, ub)`, the bounds in the model: for a box, after the intersection with the other boxes |
| `constraint_function(ocp, label)` | the constraint as a function that returns its value, a scalar for one row: of `(t, x, u, v)` (path, boxes on the state and on the control) or `(x0, xf, v)` (boundary, boxes on the variable). Its number type is that of the arguments, promoted to a float type |
| `has_default_label(ocp, label)` | whether the label was given by default, not by the user (not part of the equality of models) |

On top of these, by kind: `path_constraints_nl`, `boundary_constraints_nl`,
`state_constraints_box`, `control_constraints_box`, `variable_constraints_box` return the
block of the kind, and `dim_path_constraints_nl`, `dim_boundary_constraints_nl`,
`dim_state_constraints_box`, `dim_control_constraints_box`,
`dim_variable_constraints_box` its dimension.

### Consumer contract

The reference getters see only the reference families: the five constraint kinds above,
the Mayer and Lagrange terms (`mayer`, `lagrange`), the full and partial dynamics
(`dynamics`), and the base arguments. A model may hold more (an extension constraint
kind, cost term, dynamics form or argument), and the reference getters then say nothing
of it: a model whose constraints are all of an extension kind has every `dim_*` equal
to 0. A consumer therefore states what it handles and checks every model before reading
it:

| Function | Value |
| :--- | :--- |
| `unsupported_members(ocp; kinds, terms, dynamics, arguments)` | the members of `ocp` outside what the consumer handles, as issues: constraint kinds (symbols or strings), cost term types, dynamics form types, extension argument keys, each one member or a collection; each keyword replaces its default, the reference API (`REFERENCE_KINDS`, `REFERENCE_TERMS`, `REFERENCE_DYNAMICS`, public; splat one to add to it) |
| `check_supported(ocp; kinds, terms, dynamics, arguments)` | the same, throwing an `IncorrectArgument` that lists them; `nothing` when the consumer handles the whole model |

### Traits and predicates

| Getter | Value |
| :--- | :--- |
| `is_autonomous`, `is_nonautonomous` | time dependence |
| `has_control`, `is_control_free` | control dependence |
| `has_variable` | variable dependence |
| `has_parameter` | parameter dependence: whether an extension argument is a parameter (`parameter_dependence(a) === WithParameter`); none in v0.1 |

The traits of the time, the control and the variable, and their predicates, are those of
[CTBase.jl](https://github.com/control-toolbox/CTBase.jl) (`CTBase.Traits`), which OCM exports
again. `time_dependence(ocp)`, `control_dependence(ocp)`, `variable_dependence(ocp)` and
`parameter_dependence(ocp)` return a type: `time_dependence(ocp) === Autonomous`. `NoVariable`
and `WithVariable` are other names of `CTBase.Traits.Fixed` and `CTBase.Traits.NonFixed`, which
Julia displays. The accessors and the predicates also accept a model type, and are then
compile-time constants.

### Definition

`definition(ocp)` returns the abstract definition, `has_abstract_definition(ocp)` whether
it is not an `EmptyDefinition`, and `expression(ocp)` its expression, or `nothing`.

## Solutions

A solution of a model gathers what the solving of the problem gives: the state, the
control and the variable, the costate, the multipliers of the constraints, the value of
the cost, and a status. It is an object of type `Solution`, a subtype of
`AbstractSolution`, built by whoever solved the problem (the *producer*) and read with
getters, without knowing what produced it. OCM attaches no meaning to the status, the
message or the other information of the producer: it stores them as given.

### Trajectories

A trajectory is a function of the time, with values of one argument (state, control,
costate) or of the multipliers of a block of path constraints. It is an object of a
subtype of `AbstractTrajectory`, evaluated in one way whatever its type:

```julia
X(t)          # the value at the time t
X(ts)         # the values at the times of the vector ts
X(out, ts)    # the same, in place, into out
```

The value at one time is a number when the dimension is 1 and a vector otherwise (as in
the [callbacks](#Arguments)). On a vector of ``N`` times, the values are a vector of
length ``N`` when the dimension is 1, and a matrix with ``n`` rows and ``N`` columns
otherwise, one column per time. For a state that is an array, as that of a
[quantum model](quantum.md), the value at one time is an array of the size of the state,
and the values on ``N`` times are an array with one more dimension, the last one, of
length ``N``.

The trajectories of v0.2 are the following.

| Trajectory | Made from | Value at ``t`` |
| :--- | :--- | :--- |
| `FunctionTrajectory` | a function of ``t`` | the value of the function |
| `ConstantTrajectory` | a value | the value |
| `SampledTrajectory` | a grid ``s_1 < \dots < s_N`` and the values at its nodes | interpolated (below) |
| `SelectedTrajectory` | a trajectory with vector values and some of its components | those components (a number for one) |

A `SelectedTrajectory` has the grid and the interpolation of its trajectory. In place, it
allocates nothing when this trajectory is sampled or constant.

The values of a sampled trajectory are given as the batched values above: a vector of
length ``N`` in dimension 1, a matrix with one column per node for vectors, an array whose
last dimension is that of the nodes for arrays. Its
interpolation is `Linear()`, or `PiecewiseConstant()`, which is continuous from the right,
the value at a node holding until the next one. `SampledTrajectory` takes no other: a
producer with an interpolation of its own writes a trajectory type (developer guide).
`time_grid(X)`, `values(X)` and `interpolation(X)` give back the grid, the values and the
interpolation as stored, and `nothing` for a trajectory that is not sampled (for a
`SelectedTrajectory`, `values(X)` is `nothing`, and the two others are those of its
trajectory).

The size of the values is the first type parameter of a trajectory. The constructors read it
from the data, so that the compiler does not know the type of their result. It can be written
instead, `()` for numbers and `(n,)` for vectors of length ``n``: `SampledTrajectory{(2,)}(grid,
values)`, `ConstantTrajectory{(2,)}(value)`, `SelectedTrajectory{()}(X, rows)`. The trajectory is
the same, its type is known to the compiler, and data of another size are an error.
`Solution(ocp; …)` takes the sizes from the model, and needs none of this; for a quantum
model, whose type does not hold the size of the state, the type of the solution is not known
to the compiler.

**Size of the values.** The parameter of `AbstractTrajectory{N}` is the size of the values,
always a tuple: `()` for numbers, `(n,)` for vectors, `(n, k)` for matrices.

**Element type.** The batched values have the common type of the values at the times given:
a function may return integers at one time and floats at another.

**Domain.** A trajectory of a solution is defined on ``[t_0, t_f]``, the initial and
final times of the solution. Each trajectory has its own grid, which lies in
``[t_0, t_f]`` but need not reach its ends: between ``t_0`` and the first node, and
between the last node and ``t_f``, the value at the nearest node holds. A time outside
``[t_0 - \delta, t_f + \delta]`` throws a `DomainError`, where
``\delta`` is 8 times the spacing of the floating-point numbers at
``\max(|t_0|, |t_f|, 1)``, in the type of the times (`8 * eps(max(abs(t0), abs(tf), 1))`),
so that a grid that ends at ``t_f`` up to rounding is
accepted.

### Building a solution

```julia
sol = Solution(ocp;
    state, control, variable,
    costate, multipliers,
    objective, status, message, successful,
    iterations, constraints_violation,
    costate_normalisation, infos)
```

1. **Arguments.** `state` is required; `control` and `variable` are required when the
   model has a control or a variable, and not accepted otherwise. `costate` is optional.
   A trajectory is given as an `AbstractTrajectory`, a function of ``t``, or a pair
   `(grid, values)`, which makes a `SampledTrajectory`, interpolated with `Linear()` for
   the state and the costate and with `PiecewiseConstant()` for the control and the
   multipliers. `variable` is a number when its dimension is 1, a vector otherwise. The
   state and the costate have the shape of the state of the model.
2. **Times.** ``t_0`` and ``t_f`` are those of the model, read from `variable` when
   they are free.
3. **Multipliers.** `multipliers` is a `NamedTuple` keyed by kind, below; a kind of the
   model left out has no multipliers.
4. **Real and complex values.** The values are real, except for those of the state and of
   the costate when the state of the model is complex: real values given for them are
   then converted, so that `state(sol)` and `costate(sol)` always have complex values.
5. **Report of the producer.** `objective` (a number) and `successful` (a `Bool`) are
   required; `status` (a `Symbol`, default `:unknown`), `message` (a `String`, default
   `""`), `iterations` (an `Int` or `nothing`, the default), `constraints_violation` (a
   number or `nothing`, the default) and `infos` (a `Dict{Symbol,Any}`, empty by
   default) are optional.
6. **Checks.** The constructor checks the dimensions and shapes of every value against
   the model, that they are real where they must be, that every grid is increasing and lies in ``[t_0, t_f]`` (up to
   ``\delta``), that a trajectory given with its own domain is defined on
   ``[t_0, t_f]``, the multipliers as below, and that `costate_normalisation` is ``0`` or the sign of the criterion. It
   reports every problem at once, in an `InconsistentSolution`. A grid is never sorted
   or extended in silence. Each trajectory is evaluated once, at ``t_0``, to check the
   shape of its values (a function is not known before it is called).

### Multipliers

The multipliers follow the conventions of the maximum principle in its maximisation
form. In the normal case, ``p^0`` has the sign of the criterion: ``p^0 = -1`` for
`:min` and ``p^0 = +1`` for `:max`; ``p^0 = 0`` in the abnormal case.

**One multiplier per row.** A row of a constraint block is a scalar constraint
``c_l \le c \le c_u``, and its multiplier is one number, which its bounds say how to read:

| Row | Multiplier | Term in ``H`` or in ``G`` |
| :--- | :--- | :--- |
| ``c_l \le c`` (one finite bound) | ``\mu \ge 0`` | ``\mu\,(c - c_l)`` |
| ``c \le c_u`` (one finite bound) | ``\mu \ge 0`` | ``\mu\,(c_u - c)`` |
| ``c_l \le c \le c_u`` (two finite bounds) | ``y``, signed: ``y > 0`` when the upper bound is active, ``y < 0`` when the lower one is | ``y^+ (c_u - c) + y^- (c - c_l)`` |
| ``c = c_l = c_u`` (equality) | ``y``, signed | ``y\,(c_u - c)`` |
| no finite bound | ``0`` | none |

with ``y^+ = \max(y, 0)`` and ``y^- = \max(-y, 0)``. One rule covers all the rows: the active
side is written as a quantity ``\ge 0``, which enters with a plus sign and a non-negative
multiplier, here ``\mu`` or ``|y|``; the sign of ``y`` only tells the side. The term of a row
with two finite bounds is thus ``-y\,c`` up to a constant, as that of an equality, which is the case
``c_l = c_u``. For instance, with ``0 \le u \le 1``, the term is ``2\,(1 - u)`` for
``y = 2``, and ``2\,u`` for ``y = -2``.

The multiplier of a constraint with one finite bound does not depend on the way it is written,
as ``c \ge 0`` or as ``-c \le 0``. At an active lower bound, the multiplier is non-negative when this bound is the
only finite one, and non-positive when the row has two finite bounds.

With the rows of the path constraints that have one finite bound written ``c \ge 0``, and
``c_l \le \tilde c \le c_u`` the others, the pseudo-Hamiltonian is

```math
H = p^0 f^0 + \,^tp f + \,^t\mu\, c + \,^ty^+ (c_u - \tilde c)
  + \,^ty^- (\tilde c - c_l),
```

where every function is taken at ``(t, x, u, v)`` and the boxes on the state and on the
control add terms of the same form. Along a solution, ``p^0 f^0 + \,^tp f`` is maximised
over the admissible controls, hence ``\partial H/\partial u = 0``, and
``p'(t) = -\partial H/\partial x``. (``H`` itself, with the terms of the multipliers, is
stationary in ``u``, and need not be largest there.) With the boundary constraints written in
the same way, ``b \ge 0`` and ``b_l \le \tilde b \le b_u``, and their multipliers ``\nu`` and
``z``, the endpoint function is

```math
G = p^0 g + \,^t\nu\, b + \,^tz^+ (b_u - \tilde b) + \,^tz^- (\tilde b - b_l),
```

where every function is taken at ``(x_0, x_f, v)`` and the boxes on the variable add
terms of the same form, and

```math
p(t_f) = \frac{\partial G}{\partial x_f}, \qquad
p(t_0) = -\frac{\partial G}{\partial x_0}\cdot
```

For each component ``v_k`` of the variable,

```math
\frac{\partial G}{\partial v_k} + \int_{t_0}^{t_f} \frac{\partial H}{\partial v_k}\,\mathrm{d}t
  + H(t_f)\,\frac{\partial t_f}{\partial v_k} - H(t_0)\,\frac{\partial t_0}{\partial v_k} = 0,
```

where the last two terms are there when ``v_k`` is a free final or initial time. Finally,
``p^0``, the costate and the multipliers are not all zero.

Maximising ``J`` with ``p^0 = +1`` and minimising ``-J`` with ``p^0 = -1`` give the
same costate and the same multipliers, since ``p^0 J`` is the same function. A producer that solves a discretised problem
converts its multipliers to this convention; OCM does not check their signs, except in
the checker `TestKit.check_solution`, which the exact solutions of `TestKit` pass. The
checker tests all these conditions, the maximisation apart, for which it tests the
stationarity.

**Complex state.** When the state is complex, as that of a [quantum model](quantum.md),
the costate is a complex array of the same size, and ``\mathbf{C}^n`` is identified with
``\mathbf{R}^{2n}``, whose inner product is ``\mathrm{Re}\,\mathrm{tr}(p^* f)``. The
conventions above hold unchanged, with

```math
H = p^0 f^0 + \mathrm{Re}\,\mathrm{tr}(p^* f) + \,^t\mu\, c
  + \,^ty^+ (c_u - \tilde c) + \,^ty^- (\tilde c - c_l),
```

and with the gradient of a real function ``F`` of the complex array ``x`` defined by

```math
\frac{\partial F}{\partial x} = \frac{\partial F}{\partial\,\mathrm{Re}\,x}
  + i\,\frac{\partial F}{\partial\,\mathrm{Im}\,x}\cdot
```

The control, the variable, the constraints and their multipliers are real.

**Interior time points.** When a constraint bears on the state at an interior time point
``\tau``, its terms in ``G`` depend on ``x(\tau)`` as well, and the costate jumps there:

```math
p(\tau^+) - p(\tau^-) = -\frac{\partial G}{\partial x(\tau)}\cdot
```

The multipliers are stored as those of an endpoint constraint. A trajectory of v0.2 does
not represent the jump, and `TestKit.check_solution` reports it as not checked.

**Layout.** The multipliers of a constraint block have one value per row of the block, read
with `lower_bounds` and `upper_bounds` as in the table above. They are a trajectory for a kind of path
shape (`:path`, `:state`, `:control`) and a vector for a kind of endpoint shape (`:boundary`,
`:variable`); a block of one row has scalar values. For a path constraint, the multiplier is a
function of ``t`` in the sense of the continuous problem: a producer working on a grid divides
its discrete multipliers by the step. For a constraint on the state only, whose multiplier is
a measure, a producer gives its density on its grid; jumps are not represented. A solver that keeps a non-negative multiplier for each bound gives
``y = \mu^+ - \mu^-`` on a row with two finite bounds.

**Merged boxes.** Box constraints on the same component are [merged](#Constraints) into one
row, and the bounds that count are those of the merged row, given by
`constraint_bounds(ocp, label)`. The labels share its multiplier. With

```julia
u(t) ≥ 0, low
u(t) ≤ 1, high
```

the row is ``0 \le u \le 1``: `multiplier(sol, :low)` and `multiplier(sol, :high)` are the same
signed multiplier, negative when ``u = 0`` is active.
The other constraints are not merged, since the package does not compare functions: with

```julia
x(t) + u(t) ≥ 0, low
x(t) + u(t) ≤ 1, high
```

there are two rows, each with one finite bound and a non-negative multiplier. The same holds for
``x(0) \ge 0`` and ``x(0) \le 1``. To have one row and one signed multiplier, write one constraint,
``0 \le x(t) + u(t) \le 1``.

**Input.** The multipliers of a kind are given with one value per row of the block: as a
trajectory is for a kind of path shape (a pair `(grid, values)` is interpolated piecewise
constant), as a number (one row) or a vector for a kind of endpoint shape. For any kind, the
number `0` says that the multipliers of all the rows are zero; a kind left out says that they
are not known.

The constructor checks, for each kind given, that the kind is in the model, the shapes and
dimensions, and that the multiplier of a row without a finite bound is zero (on vectors,
on the values of sampled trajectories, and at ``t_0``, ``(t_0 + t_f)/2`` and ``t_f``
for other trajectories, which is not a proof).
`multiplier(sol, label)` gives the rows of the constraint as a `SelectedTrajectory` of
the trajectory of its block, or as a part of its vector.

### Getters of a solution

| Getter | Value |
| :--- | :--- |
| `model(sol)` | the model |
| `state(sol)`, `control(sol)`, `costate(sol)` | the trajectories (`nothing` when absent), evaluated as `state(sol)(t)`, `state(sol)(ts)` or `state(sol)(out, ts)` |
| `variable(sol)` | the value of ``v``, as stored (`nothing` when absent) |
| `initial_time(sol)`, `final_time(sol)` | ``t_0`` and ``t_f`` of the solution |
| `time_grid(sol)` | the grid of the state when it is sampled, `nothing` otherwise |
| `has_multipliers(sol, kind)` | whether the multipliers of `kind` were given |
| `multipliers(sol, kind)` | the multipliers of the block of `kind`, one per row |
| `multiplier(sol, label)` | the same for the rows of one constraint, in the order of its declaration |
| `costate_normalisation(sol)` | ``p^0`` |
| `objective(sol)`, `iterations(sol)` | as reported |
| `status(sol)`, `message(sol)`, `successful(sol)`, `infos(sol)` | as reported |
| `constraints_violation(sol)` | as reported (`nothing` when not given) |
| `computed_violation(sol, label; grid)` | computed for one constraint, below |
| `computed_violation(sol; grid)` | computed, the largest over the constraints that can be computed |

The getters return what the solution stores, not a copy. It is not to be changed: the arrays of
`variable(sol)`, of the multipliers of endpoint shape and of `time_grid(sol)`, and `infos(sol)`.
The times of the solution, for instance, are computed once from the variable, when it is built,
and would not follow.

The getters, the display and `TestKit.check_solution` apply to any subtype of
`AbstractSolution` that has the fields of a `Solution`, or that adds methods to the getters.
The getters of dimensions and names of the model (`state_dimension`, `state_name`,
`state_components`, `time_name`, …) have methods on a solution. `multipliers` and
`multiplier` throw a `PreconditionError` for a kind whose multipliers were not given, and an
`IncorrectArgument` for what is not a kind or not a label. A label or a kind can be given as a
string.

**Computed violation.** The violation of a row with bounds ``c_l`` and ``c_u`` at a value
``c`` is ``\max(c_l - c, c - c_u, 0)``. `computed_violation(sol, label; grid)` is the
largest violation of the rows of the constraint: at the points of `grid` for a constraint
of path shape (by default the grid of the state; a `PreconditionError` when there is no
grid), and at ``(x(t_0), x(t_f), v)`` or at ``v`` for a constraint of endpoint shape.
For a quantum model, an `:input` constraint is computed on the grid, a `:static` one at
``v``, and a `:point` one at the state at its time point, where it is infinite when this
time is outside ``[t_0, t_f]`` (a fixed time point after a free final time).
It is computed when called, from the function of the constraint, and not stored. A
`PreconditionError` when it cannot be: a kind whose callbacks have another shape, or a
model with extension arguments, of which a solution has no values.
A point of `grid` outside ``[t_0, t_f]``, by more than the tolerance above, is an error, as in
`TestKit.check_solution`. `computed_violation(sol; grid)` is the largest over the constraints of the model; those
whose callbacks have another shape are left out. The value reported by the producer is
`constraints_violation(sol)`, a getter: it is never replaced by a computed one.

**Display.** `show(io, sol)` prints one line (the name of the type, the status and the
objective), and `show(io, MIME"text/plain"(), sol)` the times, the dimensions, the
objective, the report of the producer, and the kinds that have multipliers.

## Display

`show(io, MIME"text/plain"(), pre)` and `show(io, MIME"text/plain"(), ocp)` print the
problem in mathematical form: arguments with their names and dimensions, times, objective,
dynamics and constraints by kind with their labels, then the abstract definition when
there is one. The functions made from statements are shown by their formulas. A pre-model also lists what is still missing for `build`. The compact form
`show(io, ocp)` prints one line.

## Errors

The exceptions are subtypes of the abstract type `CTException` of
[CTBase.jl](https://github.com/control-toolbox/CTBase.jl), each with the fields `msg` (what is
wrong), `suggestion` (how to fix it) and `context` (where it was detected).
`IncorrectArgument` also has `got` and `expected` (what was received and what was expected),
and `NotImplemented` has `required_method` (the method to define). A field that is not given is
`nothing`. `InconsistentModel` and `InconsistentSolution` are defined by OCM, the others by
CTBase (`CTBase.Exceptions`); OCM exports them all.

| Exception | Thrown when |
| :--- | :--- |
| `IncorrectArgument` | a setter or getter receives an invalid value (negative dimension, `lb > ub`, unknown kind, bad index, duplicate name) |
| `NotImplemented` | a method that an extension type must define is missing: a fallback of an extension interface (a dynamics form, an objective term, a constraint kind or declaration) is reached |
| `PreconditionError` | a call comes at the wrong moment (a second call without `replace=true`, a requirement not declared, an unknown label, a getter of a fixed time asked for its index) |
| `ParsingError` | statements of a block ([abstract syntax](abstract.md)) are not understood; it holds the vector `issues` of every problem found |
| `InconsistentModel` | `build` finds the pre-model inconsistent; it holds the vector `issues` of every problem found |
| `InconsistentSolution` | `Solution` finds its arguments inconsistent with the model; it holds the vector `issues` of every problem found |
| `DimensionMismatch` (Julia's) | a function made from statements of the [abstract syntax](abstract.md) returns a value of the wrong length or shape when it is called; the dynamics, the coefficients or a functional of a [quantum model](quantum.md) receive an array of the wrong size. These functions may be called in a GPU kernel, where the exceptions above, which hold strings, cannot be made |

## Public API

`using OptimalControlModels` exports the user API: `@def`, `@update`, `@update!`, `PreModel`, the setters, `build`,
`validate`, the editing operations, the getters, the traits and their predicates, and the
exceptions, including `Model`, `AbstractModel`, `Issue`, `name`, `dimension`,
`components` and `arguments`, and the solutions: `Solution`, `AbstractSolution` and
their getters. A package built on OCM can re-export these names; where a
name is also exported by another package loaded at the same time, qualify it
(`OptimalControlModels.Model`).

The type parameters of `Model`, and those of the constraint blocks, are not part of the API: their number and order may
change in any release. Dispatch on the traits (`time_dependence(ocp)`,
`control_dependence(ocp)`, …, which are types: `f(::Type{Autonomous})`) or use the predicates, which are compile-time constants.

The extension interfaces are public but not exported: the developer API, declared with
`Compat.@compat public` (a real `public` declaration from Julia 1.11 on, nothing on 1.10).
It consists of the following families, each an abstract type whose members are new
subtypes with methods (constraint kinds are also registered under a symbol), so that
core code never lists the members of a family.

1. **Arguments**: `AbstractArgument`.
2. **Dynamics forms**: `AbstractDynamics`, with `FullDynamics` and `PartialDynamics`.
3. **Objective terms**: `AbstractObjectiveTerm`, with `MayerTerm` and `LagrangeTerm`.
4. **Constraint kinds**: `AbstractConstraintKind`, and the kind interface below.
5. **Definitions**: `AbstractDefinition`, with `EmptyDefinition` and
   `StatementDefinition`; `definition!` and `current_definition`. The statements of a
   problem are read with `statements` (`StatementRecord`) and `has_complete_definition`.
6. **Trajectories** ([above](#Trajectories)): `AbstractTrajectory`, with
   `FunctionTrajectory`, `ConstantTrajectory`, `SampledTrajectory` and
   `SelectedTrajectory`, and the functions `value_at`, `value_at!`, `domain`,
   `with_domain` and `interpolation`.

`AbstractInterpolation`, with `Linear` and `PiecewiseConstant`, is public and not a family
to extend: `SampledTrajectory` takes these two only.

### Constraint-kind interface

| Method | Role | Default |
| :--- | :--- | :--- |
| `constraint_kind(::Val{s})` | maps the symbol `s` given to `constraint!` to the kind | required |
| `kind_symbol(kind)` | the symbol of the kind (inverse of `constraint_kind`, checked by `constraint!`) | required |
| `box_argument(kind)` | for a box kind, the key of the argument it bounds | box kinds |
| `accepted_keywords(kind)` | the keywords of `constraint!` besides `label`; core rejects the others, in `constraint!` and `update_constraint!` | boxes `(:rg, :lb, :ub)`, nonlinear `(:f, :lb, :ub, :codim_f)` |
| `declare(kind, pre; kw...)` | checks and normalises the accepted keywords, returns a declaration | boxes, nonlinear |
| `declaration_keywords(d)` | the keywords of `constraint!` that give back the declaration, used by `update_constraint!` | boxes, nonlinear |
| `requires(kind)` | the parts that must be declared first, checked by `constraint!` and again by `build` and `validate` | `()` |
| `kind_issues(kind, decls, pre)` | at `build` and in `validate`, once the requirements are met, the inconsistencies of the declarations of the kind with the pre-model, as a vector of issues | none |
| `constraint_function(kind, d, ocp)` | the function of a declaration, returned by `constraint_function(ocp, label)` | the field `f` of the declaration, in place, made out of place (an error without this field) |
| `assemble(kind, decls, pre)` | at `build`, once no issue is found, merges the declarations of the kind into one immutable block | boxes, nonlinear |
| `empty_block(kind)` | the block of dimension 0, returned by getters when the kind is absent | boxes, nonlinear |
| `signature(kind)` | the callback shape (path, endpoint, or a new one); called by core for nonlinear kinds | required for a nonlinear kind |
| `multiplier_shape(kind)` | the shape of the multipliers of the kind in a [solution](#Solutions): `PathShape()` (trajectories) or `EndpointShape()` (vectors) | `signature(kind)` for a nonlinear kind; the box kinds give theirs |
| `declaration_kind(d)` | the kind of a declaration | its field `kind` |
| `map_functions(w, d)` | the declaration with its callback `f` replaced by `w(f)`, used by `map_functions(w, ocp)`; a declaration type of an extension adds it (returning `copy(d)` when it holds no callback; the result shares no mutable state with `d`), the same holding for a new dynamics form or cost term | boxes (a copy), nonlinear; a `NotImplemented` otherwise |
| `==`, `hash`, `copy` of a declaration | equality (fields compared with `isequal`: functions by identity), consistent hash, copy of the array fields | field by field, with the default constructor |
| `block_kind(block)`, `dimension(block)` | the kind and the number of rows of a block | its fields `kind` and `length(lb)` |
| `show_math(io, kind, block, names)` | the display of the block (in `Display`) | the name of the block type |

A method that is required and missing is reported by a `NotImplemented` naming it.
A new kind therefore writes 7 methods (`constraint_kind`, `kind_symbol`,
`accepted_keywords`, `declare`, `declaration_keywords`, `assemble`, `empty_block`); a
nonlinear kind that reuses `AbstractNonlinearKind` writes 3 (`constraint_kind`,
`kind_symbol`, `signature`). A kind symbol is a global name: two packages registering the
same symbol clash, and declarations of one symbol made with two kind types are reported
by `validate` and `build`.

The display hooks are in `OptimalControlModels.Display`: `show_math` for blocks,
`term_text(term, names)` for cost terms, `dynamics_text(d, names, n)` for dynamics forms,
`definition_text(d)` for definitions, `declaration_text(d)` for declarations in the
display of a pre-model (or `declaration_text(d, names)`, for a text with the names of the problem), and `shape_arguments(shape, names)` for callback shapes. The
names of the problem are passed explicitly, as a `DisplayNames`, read with
`argument_name`, `component_names`, `path_arguments` and `endpoint_arguments`. Each hook
has a fallback, so that a model with members unknown to the display still prints.

The five kinds of v0.1 are ordinary implementations of this interface; a new kind
(interior-point constraints, integral constraints, …) is a new type with these methods,
and needs no change to existing code. The method that completes a block is named
`assemble`, not `finalize`, to avoid any confusion with `Base.finalize` ([D3](#Decisions)).

## [Not in v0.1](@id not-in-v01)

The following are designed, so that adding them changes no existing code, but not
implemented in the first release.

1. **Parameter ``\lambda``.** An argument that is not optimised, declared by
   `parameter!(pre, r)`, with the `ParameterDependence` trait. The shapes become
   `(t, x, u, v, λ)` and `(x0, xf, v, λ)`; `fix_parameter(ocp, λ̄)` returns the same
   problem with ``\lambda`` fixed to ``\bar\lambda`` (callbacks closed over
   ``\bar\lambda``, through `map_functions`), in the base shapes.
2. **Constraints and cost terms at interior time points** in the package itself (the
   registry and `time_point!` are in v0.1; the developer guide builds interior-point
   constraints as an extension).
3. **Integral constraints**, **mixed state–control box constraints**, **implicit
   dynamics**: new constraint kinds and dynamics forms.

## Decisions

The design decisions that shape this page are the following.

1. **D1.** The submodule of aliases, exceptions and traits is `OCM.Basics` (`OCM.Base`
   would shadow Julia's `Base` inside the package).
2. **D2.** `time_dependence!` is required before `build`, with no default.
3. **D3.** The kind-interface method that completes a block is named `assemble` (not
   `finalize`, which is a function of `Base`); the
   interface also has `kind_symbol`, `kind_issues` and `empty_block`.
4. **D4.** Setters impose an order only when they need a dimension to check their input;
   CTModels is stricter (state and times before the objective and
   the constraints).
5. **D5.** The default constraint label is `Symbol(kind, "_", k)`, deterministic, so that
   reopening and rebuilding a model gives the same labels.
6. **D6.** Getters of an absent control or variable return `0`, `""` and `String[]`,
   rather than throwing, so that a consumer can read every model the same way.
7. **D7.** A solution is in OCM; an initial guess is not, as it depends on the solver
   that reads it.
8. **D8.** The multipliers follow the maximisation form of the maximum principle, with
   ``p^0`` of the sign of the criterion in the normal case, and each row has one multiplier:
   non-negative for a row with one finite bound, signed for a row with two, equalities
   included, positive at the upper bound ([Multipliers](#Multipliers)).
9. **D9.** A time outside the domain of a trajectory throws, up to a few units of
   rounding at the ends, rather than extending the end values.
