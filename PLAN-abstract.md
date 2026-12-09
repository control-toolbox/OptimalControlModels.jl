**Abstract syntax in OptimalControlModels.jl — design and implementation plan**

Status: approved by jb (2026-12-07); the decisions are in §13. The pointers to `dev-note.md` refer to the development notes, kept privately by the team since 2026-12-09.

This plan adds to OCM a parser from the abstract syntax (https://control-toolbox.org/OptimalControl.jl/dev/modelling/abstract-syntax) to the functional API. It is designed from a blank page: CTParser.jl was read as a checklist of features and mistakes, not as a starting point. The strong rules of `PLAN.md` hold without exception.

```julia
ocp = @def begin                              # a new model
    tf ∈ R, variable
    t ∈ [0, tf], time
    x = (q, v) ∈ R², state
    u ∈ R, control
    x(0) == [-1, 0], (start)
    x(tf) == [0, 0], (target)
    -1 ≤ u(t) ≤ 1, (u_box)
    ẋ(t) == [v(t), u(t)]
    tf → min
end

ocp2 = @update ocp begin                      # another model; `ocp` is unchanged
    v(t) ≤ 0.8, (v_max)                       # added
    -2 ≤ u(t) ≤ 2, (u_box), replace           # replaced
    target, remove                            # removed
    q(tf) == 0
end
```

## 1. Summary

1. **Macros are needed, but only to capture.** A macro is the only way to receive `-1 ≤ u(t) ≤ 1` or `x = (q, v) ∈ R², state` as written, with access to the local constants of the user. It does the least possible: it cuts the block into statements and turns each expression into an ordinary closure (§3).
2. **No `eval`, and no need for one.** The closures are compiled where the user wrote them, so there is no world-age problem (§3).
3. **Names are resolved at run time, against the model.** This is the main difference with CTParser, which resolves them when the macro is expanded. It is what makes it possible to update an existing model with its own names, and it uses the same code for a definition and for an update (§4, §5).
4. **Models can be updated**: `@update ocp begin … end` returns a new model, `@update! pre begin … end` changes a pre-model (§5).
5. **The formulas are kept with the model**, so that the display shows them and they can be read back (§7, §8).

A throwaway prototype checked points 1 to 3 on Julia 1.10 and 1.13 (§3.3).

## 2. Scope

In: everything that the page of the abstract syntax accepts, with the same meaning; updates; the display of the formulas, and a getter for them.

Out, for now: **interior points** (`x(0.5)`) and **parameters** (`λ ∈ R, parameter`). They are rejected with a message of their own, and §9 says where they will be added.

Not considered here: the generation of code for a modeller. Initial guesses (`@init`) belong for now to the OptimalControl.jl hierarchy; this will be discussed later (jb, 2026-12-07).

## 3. Are macros and `eval` avoidable?

### 3.1 Macros

| Approach | Used by | Why not here |
| --- | --- | --- |
| Operators on symbolic objects, no macro | CasADi (Opti), Convex.jl | The user's functions receive symbols, not numbers: a function with a branch on a value, a table or a typed signature fails. "Any Julia code can be used" would no longer hold. In Julia, `a ≤ b ≤ c` means `a ≤ b && b ≤ c`, so a two-sided constraint cannot be captured by operators. |
| Functions given by the user | the functional API of OCM | It exists already; the point is to write formulas. |
| Quoted expression or string, then `eval` | — | §3.2. |
| Macros that capture expressions | JuMP, InfiniteOpt | **Chosen.** |

The macro is kept thin. It knows the *shape* of statements, not their meaning: it does not know which names are the state or the control. Everything else is ordinary functions on ordinary data, testable without a macro.

### 3.2 `eval`

1. `eval` works in the global scope: it does not see the local variables of the function that defines the problem.
2. The functions it creates are too recent for the code that is running: calling them needs `invokelatest`, which is slow and not inferred.
3. RuntimeGeneratedFunctions.jl avoids the second problem, not the first: its documentation says that it does not handle closures. It would also be a new dependency.

A macro has neither problem, since its result is compiled with the code around it. So there is no `eval`, `invokelatest` or runtime-generated function in OCM, and a test checks it on the sources.

### 3.3 How names are resolved without `eval`

In `@update ocp begin q(t) + c ≤ 1 end`, the macro cannot know that `q` is a component of the state and `c` a constant of the user: the model exists only at run time. Each place where a name of the problem *may* stand, called a **site**, becomes a choice between two readings:

```julia
# q(t) + c, as generated (simplified)
(S, z) -> (isexternal(S[1]) ? q(t) : value(S[1], z)) +
          (isexternal(S[2]) ? c    : value(S[2], z))
```

Here `z` holds `(t, x, u, v)` or `(x0, xf, v)`. `S` is computed once, when the statement is applied to the model, by looking up `:q` and `:c` among its names. Its entries are *selectors*, objects without data whose type says everything ("component 1 of the state at time `t`", "external"). The compiler therefore removes the choice. An external name is read in the scope of the user, at the time of the call, so a function may still be defined after the block.

Measured with the prototype (two-dimensional dynamics):

| | Resolved at run time | Closure written by hand |
| --- | --- | --- |
| 10⁷ calls | 0.07 to 0.08 s | the same |
| allocation per call | 0 | 0 |
| compilation per statement | about 20 ms | about 8 ms |

The type of the result is inferred; local constants, functions defined later, definition and call in the same function, and evaluation on symbolic objects instead of numbers all work. One lesson: the resolution must not be specialised on the statement (`@nospecialize`, plain vectors). A first version without this care took 190 ms per statement.

**Rejected:** resolving at expansion, as CTParser does. It is simpler for a definition, but an update would have to repeat the declarations, and there would be two mechanisms.

## 4. Meaning of a block

### 4.1 Stages

| Stage | When | Input → output |
| --- | --- | --- |
| 1. Syntax | expansion | block → statements (plain data: role, parts, label, mark, line) |
| 2. Capture | expansion | expression → sites and closure |
| 3. Resolution | run time | statements and names of the pre-model → selectors, kind of each constraint, dependence on time |
| 4. Application | run time | resolved statements → calls to the setters of the functional API |

Stage 4 uses only the public setters. A block therefore gives exactly the model that the functional API would give, with its checks.

### 4.2 Names

1. A name in an expression is, in this order: a local name of the expression itself (index of a comprehension, argument of an anonymous function); an alias of the block; a name of the problem; a name of the user.
2. `$name` always means the user's value, read once when the block is run, even if the problem has the same name. This matters for updates, where the names of the model are not in sight.
3. The automatic names `x₁`, `x1`, … exist exactly for the components of the model, without the limit of 9: with `x ∈ R^n` and `n = 12`, `x₁₂` is a component and `x42` is a name of the user (CTParser issue 403).
4. `R²¹` and `R¹⁰⁰` are read like `R²`; `Rⁿ` stays rejected (CTParser issue 402).

### 4.3 Times

1. The state is evaluated at the time `t`, at the initial time or at the final time; the control at `t` only.
2. The initial and final times are recognised by *value* when they are fixed and by name when they are free: after `t ∈ [t0, 1], time` with `t0 = 0`, both `x(t0)` and `x(0)` are the initial state. CTParser compares the text, so that only `x(t0)` is accepted. A model does not keep the text of its bounds, so an update needs the comparison of values.
3. A free time is one component of the variable, as in the functional API.

### 4.4 Statements

| Statement | Setter |
| --- | --- |
| `v ∈ R^q, variable`, `x ∈ R^n, state`, `u ∈ R^m, control`, with or without names of components | `variable!`, `state!`, `control!` |
| `t ∈ [a, b], time` | `time!` |
| `ẋ(t) == e`, `∂(x)(t) == e`, `derivative(x)(t) == e` | `dynamics!(pre, f!)` |
| `∂(q)(t) == e`, `∂(x[i])(t) == e`, `∂(x[rg])(t) == e`, with `rg` any set of rows (`1:2`, `1:2:3`, `[1, 3]`) | `dynamics!(pre, rg, f!)` |
| `lb ≤ e ≤ ub`, one-sided forms, `e == b`, with an optional label | `constraint!` |
| `e → min`, `e → max`, with or without integrals | `objective!` |
| `a = e` | none: an alias, local to the block |

**Kind of a constraint.** It follows from the sites of the constrained expression.

| The expression is or contains | Kind |
| --- | --- |
| exactly `x(t)`, `x[rg](t)` or a component; the same for `u`; the same for `v` without time | box `:state`, `:control`, `:variable` |
| `x(t)` or `u(t)`, and no value at an end point | `:path` |
| the state at an end point, or the variable alone in a formula, and neither `x(t)`, `u(t)` nor `t` | `:boundary` |
| the state at an end point together with `x(t)`, `u(t)` or `t` | error |
| nothing of the problem, or `t` alone | error |

**Time dependence.** The problem is autonomous when no expression contains `t` outside `x(t)` and `u(t)`. For an update, see §5.3.

**Values.** A vector literal `[a, b]` is evaluated without allocation and written entry by entry; another expression is written by broadcast. A wrong length is an error that gives the statement. Arguments of dimension 1 are scalars, as everywhere in OCM.

**Order.** Statements are sorted by role before they are applied: variable, time, state, control, then the rest. The order in the block is therefore free, for the aliases too (an alias used before its definition would otherwise silently be read as a name of the user).

### 4.5 What is accepted in addition to the page

Each of these is rejected today for a reason of implementation, not of mathematics.

1. `1 ≤ x₂(t)`, read as `x₂(t) ≥ 1`: there is no other meaning.
2. A cost with any number of terms, `(tf - t0) + q(tf) + 0.5∫(u(t)^2) → min`, without added parentheses. Several integrals are added into one integrand. A factor of an integral may contain constants and the variable, not the time nor the state.
3. Any order of the declarations (§4.4), `R²¹`, and `x₁₂` with a symbolic dimension (§4.2).
4. `ẋ₁(t) == e` and `q̇(t) == e` for one component, unless `q̇` is an alias of the block.

### 4.6 What stays rejected

Each with the line, the reason and the form to write: `ẋ(t) = e`; an alias defined twice; `u = (z,) ∈ R, control`; a state or a control without a time; `u(0)`; `x(0.5)`; a bound that depends on the problem on both sides (`x₁(t) ≤ u(t)`, decision 4 of §13); a scalar bound on a vector, when the dimension is known (CTParser issue 400); a label on the dynamics or on the cost; `operator` or `operators` after the expression of an alias, reserved for a later extension, and `replace` or `remove` there (`dev-note.md`, 2026-12-07).

## 5. Updating a model

### 5.1 What others do

| Package | Model | Update |
| --- | --- | --- |
| JuMP | mutable | incremental by nature: each `@constraint(model, …)` adds one. Removal with `delete`, and `unregister` to free a name. Bounds with functions such as `set_normalized_rhs`. |
| InfiniteOpt | mutable, on JuMP | the same, with `∂(y, t)` and `y(0)` in the constraints |
| CasADi (Opti) | mutable | incremental: `opti.subject_to(…)` |
| `@def` of CTParser | immutable | none: the problem is written again |

Two lessons. The incremental style is natural, and a redefinition must be explicit. But in these packages the names are variables of Julia, which the user must still have at hand. In OCM they belong to the model, so they are still there when the model comes from another file or function.

### 5.2 Proposal

| Form | Effect |
| --- | --- |
| `@def begin … end` | a new `Model` |
| `@update ocp begin … end` | a new `Model`; `ocp` is unchanged, as with `update_constraint` and `rebuild` |
| `@update! pre begin … end` | changes the `PreModel`, as the setters do |

A problem can be written in several steps, which also answers CTParser issue 32:

```julia
pre = PreModel()
@update! pre begin t ∈ [0, 1], time; x ∈ R², state; u ∈ R, control end
@update! pre ẋ(t) == [x₂(t), u(t)]            # one statement needs no block
@update! pre ∫(u(t)^2) → min
ocp = build(pre)
```

### 5.3 Rules

1. **Adding** is the default. A statement for something that exists (the state, the dynamics, the cost, a label in use) is an error, as with the setters.
2. **Replacing** is marked by a last word, as the roles are: `…, replace`. A constraint to replace is found by its label. It may change kind, and keeps its position when it does not.
3. **Removing**: `label, remove`; also `u, remove` for the control or the variable. If a label and an argument have the same name, the statement is an error that gives the function to call.
4. The words `replace` and `remove` can therefore not be labels in a block.
5. **All or nothing.** The block is applied to a copy, and the pre-model changes only if every statement succeeds.
6. **Time dependence.** A statement that contains `t` makes the problem non-autonomous. Otherwise, what `time_dependence!` declares is kept; without it, the problem is autonomous if every function that has the time among its arguments comes from a statement. It is read from the functions, so that it holds after any edit (`dev-note.md`, 2026-12-07, R2).
7. **Both styles mix.** A model written with the functional API can be updated by a block, and the converse. The names are those given to the setters.
8. **Aliases** are local to their block. A later version could store them; nothing here prevents it.

**Rejected:** silent replacement (it hides mistakes); a macro `@def!` (nothing says that it updates); `@update` changing a built model (models are immutable).

## 6. Errors

1. A new exception `ParsingError <: OCMException`, with the usual `reason`, `suggestion` and `context`, and the list of issues. Each issue gives the file, the line and the statement as the user wrote it.
2. All the errors of a block are reported at once. An error in a declaration does not produce errors in the statements that use it.
3. Errors are thrown when the block is run, not when it is expanded: they can be caught, and are not wrapped in a `LoadError`.
4. An exception thrown by a setter keeps its type, with the line of the statement added to its context.

## 7. Definition and display

Today, `definition(ocp)` is one opaque expression, and nothing says whether it still matches the model after an edit. With updates this would be wrong often.

1. A new definition type, `StatementDefinition <: AbstractDefinition`, holds one *record* per statement: the item it declares (the state, the dynamics of rows 1 to 2, the constraint `:u_box`, …), the expression as written, the expression with its aliases replaced, and the line.
2. A record is *live* when the item of the model is still the one it created (the same function, or an equal box). So `dynamics!(pre, f!; replace=true)` makes the record of the old dynamics obsolete, without any change in the setters. Getters and display ignore obsolete records, and `build` drops them.
3. `expression(ocp)` gives a block made of the live records, which defines the same problem again when every part comes from a statement (`has_complete_definition`).
4. **Display.** OCM already prints models and pre-models. With a live record, the formula replaces the generic text; without one, nothing changes:

```text
  dynamics   dx/dt = [v(t), u(t)]                      instead of  dx/dt = f(t, x(t), u(t), tf)
    boundary (4 rows)
      :start  x(0) = [-1.0, 0.0]                       instead of  b(x(t0), x(tf), tf)[1:2] = …
```

`ExpressionDefinition` stays, for expressions given by other programs.

## 8. Reading the formulas

One getter, `statements(ocp)` (public, not exported), returns the live records, each with its item and its expressions. The functions of the model are read with the getters that exist already. The predicate `has_complete_definition(ocp)` says whether they define the whole problem (R2, finding 12). Nothing else is added until a use appears: the modules of §10 are not public.

## 9. Later extensions

| Extension | Where it enters |
| --- | --- |
| interior points (CTParser issue 1) | the resolution of times (§4.3) looks at all the time points of the registry; a selector "state at point k"; a constraint kind, as in the developer guide |
| parameters | a role `parameter` and a selector for the new argument |
| declarations with bounds, `u ∈ [-1, 1], control`, `tf ∈ R₊, variable`, `x ∈ R × [0, 1], state` (CTParser issues 30, 385) | syntax only: a declaration and a box |
| several declarations in one line, `(t, x, u) ∈ [0, 1] × R³ × R²` (CTParser issues 30, 385) | syntax only: the roles follow from the order |
| states, controls and variables that are matrices or tensors, real or complex (CTParser issue 181) | first the functional API: the dimension of an argument becomes a size; then the sets of the declarations and the indices `X[i, j](t)` |
| problems with several phases (CTParser issue 290) | first the functional API: several models and the conditions that link them |
| Lie and Poisson brackets in the formulas (CTParser issue 385) | to assess: today, a function or a macro of another package, called in the formula |
| constraints with a meaning of their own, such as a loss region (CTParser issues 1, 29) | a word after the constraint, and a constraint kind, as in the developer guide |
| connection of the functional API with ModelingToolkit (MTK) | a package extension, or a package of its own, so that OCM gets no dependency; to be planned later (jb, 2026-12-07). Directions to assess: an OCM model from an MTK system, and the converse |
| new roles in general | the role word is dispatched on (`Val(:state)`), so an extension adds methods |

Until then, if a model has extension arguments, the functions made from a block accept and ignore them, and the use of their names in a block is an error.

## 10. Code

| Submodule | Content | Depends on |
| --- | --- | --- |
| `OCM.Syntax` | stages 1 and 2: statements, aliases, sites, closures; pure functions on expressions | `Basics` |
| `OCM.Resolution` | stage 3: selectors, names, times, kinds, time dependence | `Syntax`, the pre-model getters |
| `OCM.Abstract` | stage 4, `StatementDefinition`, the three macros | the setters, `Editing` |

`Display` gets methods for the new definition. No new dependency: the grammar is small enough for plain functions on `Expr`, without MLStyle. Estimated size: 900 to 1200 lines of source.

Changes in existing code: `ParsingError` in `Basics`; hooks in `Display`. The setters do not change, except `dynamics!(pre, rg, f!)`, which accepts any set of rows and not only consecutive ones (jb, 2026-12-07).

## 11. Tests

1. **Syntax**: each form of §4.4 to §4.6, on expressions, without a macro.
2. **Equivalence**: every problem of `TestKit` written both ways; same getters, same values of the functions at random points, `check_conventions` passes.
3. **The page itself**: every example, accepted or rejected, is a test.
4. **Replay of the tests of CTParser** on the functional API, as was done for CTModels: the count of assertions that pass, and a reason for each of the others, in `legacy.md`. Run by hand; CTParser does not become a dependency.
5. **Scope**: local constants, functions defined later, a problem defined in a function and used there, in a precompiled package, in a loop; comprehensions and anonymous functions whose local names hide those of the problem; `$name`.
6. **Updates**: each rule of §5.3, the atomicity, mixed styles, and equality between an updated model and the same model written at once.
7. **Collection of problems** (jb, 2026-12-07): the 22 problems of [OptimalControlProblems.jl](https://control-toolbox.org/OptimalControlProblems.jl/dev/guide/get) written with `@def` are all parsed. The functions of each are evaluated, and compared with the scalarised version of the collection when there is one. The package does not become a dependency.
8. **Quality**: inference, no allocation for vector literals, JET and Aqua clean, no `eval` in the sources, and a limit on the compilation time per statement.

## 12. Phases

One branch and one pull request per phase, with `/code-review medium` and green CI. The pull requests of the phases go into the branch `abstract-syntax`, which is merged into `main` after the independent review and its fixes, without waiting for the registration (jb, `dev-note.md`, 2026-12-07). v0.1.0 (#20) then includes the parser.

| Phase | Deliverable | Exit criterion |
| --- | --- | --- |
| 0 | Decisions of §13 | jb's approval |
| 1 | Specification page `abstract.md`: grammar, names, times, updates, errors | reviewed by jb |
| 2 | `Syntax` | tests 1; sites correct under local scopes |
| 3 | `Resolution` | kinds, times and dependence on time, on hand-made pre-models |
| 4 | `@def`, `ParsingError`; `dynamics!` on any set of rows | tests 2, 3, 5 |
| 5 | `StatementDefinition`, display, `statements` | snapshots; obsolete records detected |
| 6 | `@update`, `@update!` | tests 6 |
| 7 | Replay of CTParser, section on CTParser in `legacy.md`; the 22 problems of OptimalControlProblems.jl | every difference has a reason; every problem is parsed |
| 8 | Tutorial, page on updates, developer guide; independent review | docs online; findings handled |

Phases 2 and 3 carry the risk and are reviewed before the others build on them.

**Risks.**

1. *Sites under local scopes* (comprehensions, `let`, anonymous functions, macros used inside an expression). The analysis covers a stated list of Julia forms and rejects the others with a message, instead of guessing.
2. *Name clashes in updates*: a constant of the user hidden by a name of the model. `$name` solves it, and the display of the model shows its names.
3. *Compilation time* on large problems: measured from phase 2 on, with precompilation of the resolution.

## 13. Decisions

Taken by jb on 2026-12-07: option (a) for 1 to 5, option (b) for 6.

1. **Resolution of names:** (a) at run time, one mechanism for definitions and updates; (b) at expansion, updates having to repeat the declarations.
2. **Names of the macros:** (a) `@def`, `@update`, `@update!`; (b) others. The forms `@def ocp begin … end` and its trailing `true` are not kept: the first is `ocp = @def …`, and the display shows what the trace showed.
3. **Marks in updates:** (a) `…, replace` and `label, remove` inside the block; (b) an option of the macro for the whole block, and removal by functions only.
4. **Bounds that depend on the problem** (CTParser issue 401): (a) only exchange the sides, `1 ≤ x₂(t)`, which is also the position of ocots; (b) also accept `x₁(t) ≤ u(t)`, stored as left minus right. Going from (a) to (b) later breaks nothing, while the converse would.
5. **Definition:** (a) one record per statement, with obsolete records detected; (b) the whole block as one expression, as today.
6. **Start:** (a) after the registration of v0.1.0; (b) now, in parallel, merged after it.
