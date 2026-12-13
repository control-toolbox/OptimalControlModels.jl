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
| :--- | :--- |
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
   is any expression of the user, with an integer value. `ℝ` can be written for `R`. `Rⁿ` is
   a name for Julia, and is rejected.
3. **Dynamics.** They are given at once, or on any sets of rows that cover the state:
   one component (`∂(x₁)(t)`, `ẋ₁(t)`, `∂(x[1])(t)`), a range (`∂(x[1:2])(t)`,
   `∂(x[1:2:3])(t)`), or a vector of rows (`∂(x[[3, 1]])(t)`, in this order).
4. **Labels.** A constraint may end with a label: `x(0) == [-1, 0], start`. An integer
   `k ≥ 0` gives the label `:eqk`. `replace` and `remove` are reserved.
5. **Aliases.** An alias is replaced by its expression everywhere in the block. It is
   local to the block, and defined once, anywhere in it. It may stand for a component
   (`w = x₂`, then `w(t)`, `ẇ(t)`) or for a formula, with its times (`D = drag(x₁(t))`,
   then `D`) or without (`e = x₁ + u`, then `e(t)`). It cannot have a name of the problem:
   `tf = 2` is an error when `tf` is the variable, and an equation is written `tf == 2`.
   Since it is local, it takes no mark: `a = b, replace` and `a = b, remove` are errors.
   So is `a = (b, replace)`, the same expression for Julia; `a = (b, $replace)` gives the
   function `replace`.
6. **Reserved words.** `operator` and `operators` after an expression declare the operators
   of a quantum problem: `a = M, operator`. Without a quantum state, this is an error. So is
   `a = (M, operator)`, which is the same expression for Julia. Write `a = (M, $operator)`
   for a value defined outside the block. They are ordinary names elsewhere.

## Names

A name in an expression is, in this order:

1. a local name of the expression (the index of a comprehension, the argument of an
   anonymous function, a name of a `let`);
2. an alias;
3. a name of the problem: the time, the arguments and their components;
4. a name of the user, read in the scope where the block is written.

The components of an argument `x` also have the names `x₁` and `x1`, `x₂` and `x2`, …, up
to its dimension, unless they name something else in the problem.

The values of the user are read at two moments. In a formula (dynamics, cost, constrained
expression), they are read when the functions of the model are called, as in any function.
Dimensions, bounds of the time, bounds of the constraints, rows, and the times at which the
state is evaluated are read once, when the block is run:

```@example abstract
a = 1.0
ocp = @def begin
    t ∈ [0, 1], time
    x ∈ R, state
    ẋ(t) == a * x(t)
    x(t) ≤ a, c
    x(1) → min
end
a = 2.0
dx = zeros(1)
dynamics(ocp)(dx, 0.0, 1.0, nothing, nothing)
dx, constraint_bounds(ocp, :c)      # the new value, and the old one
```

`$a` is the value of `a` when the block is run, even when `a` is also a name of
the problem. It is a value: it cannot be a label, a name or a role. `∂`, `derivative`,
`∫` and `integral` are words of the syntax: `$integral(f, 0, 1)` calls a function of the user
with such a name.

A name that is neither one of the problem nor defined when the block is run gives a warning
when it is used as a value (`a`) or evaluated at a time: it is most often a misspelling, such
as `x_2(t)` for `x₂(t)`. A function, as in `g(x(t), u(t))`, can be defined after the block.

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
   `x(t0)` and `x(0)` are the initial state. A free time is recognised by its name. A
   variable of the user is a time only if it is in the declaration of the time; `$a` is
   always accepted. With `s ∈ [0, 1], time` and `t = 1.0` outside the block, `x(t)` is thus an
   error, rather than the final state: write `x(s)`, `x(1)` or `x($t)`. After `time!(pre; …)`,
   which is not a statement, write `x(1)` or `x($T)`.
3. The control is evaluated at the time only: `u(t)`.
4. `(e)(t)` is the formula `e` with its names evaluated at `t`: `(x₁^2 + u)(t)` is
   `x₁(t)^2 + u(t)`. Parentheses after a formula are thus never a product: write
   `x₁(t) * (1 - x₁(t))`, since `x₁(t)(1 - x₁(t))` is an error.
5. The problem is autonomous when no formula contains the time elsewhere than in `x(t)` and
   `u(t)`.

## Constraints

One side of a constraint depends on the problem, the others do not. The kind follows from
the expression constrained.

| The expression | Kind |
| :--- | :--- |
| is `x(t)`, `x[rg](t)` or a component of the state | box, `:state` |
| is `u(t)`, `u[rg](t)` or a component of the control | box, `:control` |
| is `v`, `v[rg]` or a component of the variable | box, `:variable` |
| contains `x(t)` or `u(t)` | `:path` |
| contains the initial state, the final state, or the variable only | `:boundary` |

An expression that contains both the current time and the initial or final state is
rejected. A bound has one value for each component of the expression. A side is not itself a
relation: `(0 ≤ x₁(t)) ≤ 1` is refused, to be written `0 ≤ x₁(t) ≤ 1`. A condition can be used
inside a formula, as in `ifelse(t ≤ 1, x₁(t), x₂(t)) ≤ 1`.

## Cost

The cost is a sum of terms. The terms with an integral give the Lagrange cost, the others
the Mayer cost. An integral may have factors, made of constants and of the variable:
`tf + λ * ∫(u(t)^2) / 2 → min`. The part outside the integral reads the problem: `tf → min`
is refused when `tf` is not declared, even if `tf` has a value outside the block. A literal
(`0 → min`, for a feasibility problem) and a value of the user (`$a → min`) are accepted.

## Updates

`@update ocp` gives a new model, `ocp` being unchanged; `@update! pre` changes a pre-model.
Both take one statement, or a block.

```@example abstract
ocp = @def begin
    t ∈ [0, 1], time
    x = (q, v) ∈ R², state
    u ∈ R, control
    x(0) == [-1, 0], start
    -1 ≤ u(t) ≤ 1, u_box
    ẋ(t) == [v(t), u(t)]
    ∫(u(t)^2) → min
end

@update ocp begin
    -2 ≤ u(t) ≤ 2, u_box, replace
    start, remove
    q(t) + v(t) ≤ 1
end
```

1. **A statement adds.** If what it declares exists already (the state, the dynamics, the
   cost, a label), it is an error, as with the setters.
2. **`…, replace`** declares it again. A constraint is found by its label; it keeps its
   position, unless its kind changes.
3. **`label, remove`** removes a constraint; `u, remove` removes the control or the variable
   of this name. The removals are applied first.
4. **All or nothing.** If a statement fails, nothing is changed.
5. **Names** are those of the model, also when it was written with the functional API or
   elsewhere: `$a` is safe for a value of the user. Aliases are local to their block.
6. **Time dependence.** A statement that contains the time makes the problem
   non-autonomous. Otherwise, what `time_dependence!` declares is kept, and without it the
   problem is autonomous when the dynamics, the integral cost and the path constraints all
   come from statements. A function given by hand for one of them may depend on the time, and
   `time_dependence!` is then needed, as with the setters.
7. **Arguments that change.** When an argument is removed, or declared again with another
   dimension, the statements that read it have to be declared again in the same block
   (`…, replace`): the update is refused otherwise. A statement that reads only components
   that are still there, by their names, as `x₁(t) + x₂(t) ≤ 1`, is kept.
8. A name that is both a label and an argument cannot be removed with `name, remove`: use
   `remove_constraint!`, `remove_control!` or `remove_variable!`.

A problem can thus be written in several steps:

```@example abstract
pre = PreModel()
@update! pre begin
    t ∈ [0, 1], time
    x ∈ R², state
    u ∈ R, control
end
@update! pre ẋ(t) == [x₂(t), u(t)]
@update! pre ∫(u(t)^2) → min
build(pre)
```

## Definition

The model keeps its statements, with the aliases replaced, and shows their formulas.

1. `OptimalControlModels.statements(ocp)` returns one record per statement: the item it
   declares (`item`), the statement as written (`source`) and with the aliases replaced
   (`expanded`), its `line`, and its `formulas`.
2. `expression(ocp)` is a block made of these statements. It defines the whole problem, and
   can be given to `@def`, when `OptimalControlModels.has_complete_definition(ocp)` is
   `true`; it is `false` when a part was declared with the functional API, which is then not
   in the block.
3. A record is dropped when it no longer holds: its item was removed or declared again with
   the functional API, or one of its names or times has changed. The display then comes
   back to the generic form, `f(t, x(t), u(t))` (`f(x(t), u(t))` for an autonomous problem).
4. An update replaces a definition stored by another parser
   (`OptimalControlModels.definition!`), which no longer holds.

## Functions

A vector literal `[a, b]` is evaluated without allocation. Any other expression has to give
a number or a vector of the right length; otherwise, the function throws a
`DimensionMismatch` with the statement. A cost has to give a number: `x(1) → min` with a state
of dimension 2 is an error when the block is run, since the expression shows its length, and
`2x(1) → min` when the function is called. As everywhere in OCM, an argument of dimension 1
is a scalar.

In a script, a formula that reads a global variable is slow, as any function of Julia:
declare it `const`, or write `$a`. In a function that both writes a problem and evaluates it
many times, pass the model to another function, since its type is known only when the block is
run.

A slice of the state, of the control or of the variable, as `x[1:2](t)` or `x(t)[1:2]`, is a
view: a formula must not modify it. The arrays of the user are indexed as in Julia.

A formula can use calls, operators, broadcasts, indexing, comprehensions, conditions,
anonymous functions, `let`, `begin` blocks with assignments, and macros, except those that
only speak to the compiler (`@inbounds`, `@simd`). Other forms of
Julia (loops, function definitions, …) go to a function defined outside the block.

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
