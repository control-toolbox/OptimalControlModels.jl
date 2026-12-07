# Abstract syntax

A problem can be written almost as on paper, in a block given to the macro `@def`:

```@example abstract
using OptimalControlModels

ocp = @def begin
    tf ∈ R, variable
    t ∈ [0, tf], time
    x = (q, v) ∈ R², state
    u ∈ R, control
    -1 ≤ u(t) ≤ 1, u_box
    x(0) == [-1, 0]
    x(tf) == [0, 0]
    ẋ(t) == [v(t), u(t)]
    tf → min
end
```

The block is translated into calls to the setters of the [functional API](spec.md), and to
nothing else: it gives the model that these setters give, with their checks. This page is
the specification of the syntax.

## Statements

The order of the statements is free.

| Statement | Meaning |
| --- | --- |
| `v ∈ R^q, variable` | `variable!` |
| `x ∈ R^n, state` | `state!` |
| `u ∈ R^m, control` | `control!` |
| `x = (a, b) ∈ R², state` | the same, with names for the components |
| `t ∈ [a, b], time` | `time!` |
| `ẋ(t) == e` | `dynamics!(pre, f!)` |
| `∂(a)(t) == e`, `∂(x[rg])(t) == e` | `dynamics!(pre, rg, f!)` |
| `lb ≤ e ≤ ub`, `e ≤ ub`, `e ≥ lb`, `e == b` | `constraint!` |
| `e → min`, `e → max` | `objective!` |
| `a = e` | an alias |

1. `in`, `<=`, `>=`, `=>`, `derivative` and `integral` can be written for `∈`, `≤`, `≥`,
   `→`, `∂` and `∫`.
2. **Dimensions.** `R` is of dimension 1, `R²` and `R^2` of dimension 2, and `n` in `R^n`
   is any expression of the user. `Rⁿ` is a name for Julia, and is rejected.
3. **Dynamics.** They are given at once, or on any sets of rows that cover the state:
   one component (`∂(x₁)(t)`, `ẋ₁(t)`, `∂(x[1])(t)`), a range (`∂(x[1:2])(t)`,
   `∂(x[1:2:3])(t)`), or a vector of rows (`∂(x[[3, 1]])(t)`, in this order).
4. **Labels.** A constraint may end with a label: `x(0) == [-1, 0], start`. An integer `k`
   gives the label `:eqk`. `replace` and `remove` are reserved.
5. **Aliases.** An alias is replaced by its expression everywhere in the block. It is
   local to the block, and defined once, anywhere in it. It may stand for a component
   (`w = x₂`, then `w(t)`, `ẇ(t)`) or for a formula (`e = x₁ + u`, then `e(t)`).

## Names

A name in an expression is, in this order:

1. a local name of the expression (the index of a comprehension, the argument of an
   anonymous function, a name of a `let`);
2. an alias;
3. a name of the problem: the time, the arguments and their components;
4. a name of the user, read in the scope where the block is written.

The components of an argument `x` also have the names `x₁` and `x1`, `x₂` and `x2`, …, up
to its dimension, unless they name something else in the problem.

The values of the user are read when the functions of the model are called, as in any
function. `$a` is the value of `a` when the block is run, even when `a` is also a name of
the problem:

```@example abstract
u = 2.0
ocp = @def begin
    t ∈ [0, 1], time
    x ∈ R, state
    u ∈ R, control
    ẋ(t) == $u * u(t)
    x(0) == 0
    x(1) - ∫(u(t)^2) → max
end
lagrange(ocp)(0.0, 0.0, 3.0, nothing)
```

## Times

1. Each bound of the time is a number, or one component of the variable (a free time).
2. The state is evaluated at the time (`x(t)`), at the initial time or at the final time.
   A fixed time is recognised by its value: with `t ∈ [t0, 1], time` and `t0 = 0`, both
   `x(t0)` and `x(0)` are the initial state. A free time is recognised by its name.
3. The control is evaluated at the time only: `u(t)`.
4. `(e)(t)` is the formula `e` with its names evaluated at `t`: `(x₁^2 + u)(t)` is
   `x₁(t)^2 + u(t)`.
5. The problem is autonomous when no formula contains the time elsewhere than in `x(t)` and
   `u(t)`.

## Constraints

One side of a constraint depends on the problem, the others do not. The kind follows from
the expression constrained.

| The expression | Kind |
| --- | --- |
| is `x(t)`, `x[rg](t)` or a component of the state | box, `:state` |
| is `u(t)`, `u[rg](t)` or a component of the control | box, `:control` |
| is `v`, `v[rg]` or a component of the variable | box, `:variable` |
| contains `x(t)` or `u(t)` | `:path` |
| contains the initial state, the final state, or the variable only | `:boundary` |

An expression that contains both the current time and the initial or final state is
rejected. A bound has one value for each component of the expression.

## Cost

The cost is a sum of terms. The terms with an integral give the Lagrange cost, the others
the Mayer cost. An integral may have factors, made of constants and of the variable:
`tf + λ * ∫(u(t)^2) / 2 → min`.

## Functions

A vector literal `[a, b]` is evaluated without allocation. Any other expression has to give
a number or a vector of the right length; otherwise, the function throws a
`DimensionMismatch` with the statement. As everywhere in OCM, an argument of dimension 1
is a scalar.

A formula can use calls, operators, broadcasts, indexing, comprehensions, conditions,
anonymous functions, `let` and macros. Other forms of Julia (loops, assignments, …) go to
a function defined outside the block.

## Errors

All the errors of a block are reported at once, in a `ParsingError`, each with its
statement, its file and its line:

```@example abstract
try #hide
@def begin
    t ∈ [0, 1], time
    x ∈ R², state
    u ∈ R, control
    ẋ(t) == [x₂(t), u]
    x(0.5) == [0, 0]
    ∫(u(t)^2) → min
end
catch e; showerror(stdout, e); end #hide
```

When the only error comes from a setter, its exception keeps its type, with the statement
added to its context. What is missing (no dynamics, no cost) is reported by `build`.

## Not in the syntax

Interior time points, parameters and other extensions of the problem class are written with
the functional API. The functions made from a block accept the extension arguments and
ignore them.
