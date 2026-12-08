**Differences with CTModels.jl**

This file lists what differs between OptimalControlModels.jl (OCM) and the part of CTModels.jl (v0.21.4) that describes problems, and why. It is meant for the packages that move from CTModels to OCM. The abstract syntax is compared with CTParser.jl in §9. Solutions, initial guesses, plots and serialisation are outside OCM, and are not listed.

The rule: OCM does what is clean and safe for OCM. A feature of CTModels is kept when it is useful in itself, never for compatibility alone. Every difference is listed here with its reason, and tested in `test/ctmodels/differences.jl` when it can be. `test/ctmodels/names.jl` gives the place in OCM of each name exported by CTModels.

## 1. What is covered

**In short.** OCM has every feature of CTModels that describes a problem, except the calls that it rejects on purpose (§3) and what belongs to other packages (§6). No feature is missing without a reason given here. This was checked in three ways.

1. **Names.** CTModels exports 123 names in the modules that describe problems. 71 are in OCM with the same name and role, 35 have another name or are a combination of names, 17 are absent: 8 about solutions, 6 aliases or internal types, 2 Hamiltonians, 1 about solving. The list is in `test/ctmodels/names.jl`.
2. **Ported tests.** The functional tests of CTModels on the description of problems are ported to the conventions of OCM, in `test/ctmodels`, and extended: 1609 assertions, which all pass, at each run of the test suite. The validation of names was also compared on 71824 pairs of calls: same answers, with the same types of exceptions.
3. **Replay.** The test files of CTModels themselves, unmodified, run on OCM through a layer that translates names and forms (`test/ctmodels/replay`). Of the 73 test files of CTModels, 45 are about solutions, initial guesses, plots, serialisation or the package itself, and 2 about Hamiltonians and ExaModels (§6). The other 26 have 1312 assertions:

| | Assertions |
| --- | ---: |
| Pass on OCM | **873** |
| Do not pass: outside the description of problems | 171 |
| Do not pass: internals of CTModels | 75 |
| Do not pass: text of messages and display | 96 |
| Do not pass: differences of behaviour, all motivated | 97 |
| Total | 1312 |

Hence 439 assertions do not pass, for these reasons:

| Assertions | What they check | Why they do not pass |
| ---: | --- | --- |
| 171 | Solutions, initial guesses, serialisation, plots, solving, within files that also describe problems | Outside OCM. 81 of them are one file on the display of types, which starts by building solutions; OCM tests the display of the parts of a problem in `test/test_display.jl`. |
| 96 | The exact text of messages, warnings and display | OCM has its own texts (§7). |
| 75 | Types, fields and functions that CTModels does not export, and traits of CTBase | The internals differ. What they compute (stacked constraints, constraint by label, merge of boxes) is tested through the public functions. |
| 18 | Labels of unnamed constraints made by `gensym` | Readable labels, `:path_1` (§4). |
| 17 | `expression` of an empty definition, and identity of the expression stored | `nothing`, and a copy (§4). |
| 17 | Types that do not implement the interface: a model without getters (15), a vector that is not an `AbstractVector` (2) | The `MethodError` of Julia, which names the missing method (§4, §7). |
| 16 | The type of the exception | An exception is thrown in all 16 cases, of another type (§7). |
| 11 | Setters called in another order are rejected | The order is free (§3). |
| 10 | Names of the time points | `t0`, `tf` (§4). |
| 4 | Bounds that are all infinite are accepted | Rejected (§3). One call is concerned; it stops the set, and the 3 other calls are accepted by OCM. |
| 3 | Objects that stand for an absent control or variable | `nothing` (§2). |
| 1 | `PreModel <: AbstractModel` | A pre-model is not a model (§2). |

The replay also found features that had been lost, now restored: the display of the parts of a problem on one line, and a type-stable `constraint_rows`.

**Limits of these checks.** The layer translates `variable!(pre, 0)` to no call, and rebuilds some internal functions of CTModels from the public ones of OCM. The tests do not solve problems: the use of OCM by the packages that solve is still to be checked there.

## 2. Conventions

1. **Arguments of dimension 1 are scalars in callbacks.** CTModels passes vectors of length 1. OCM passes `x`, not `[x]`, for a state, a control or a variable of dimension 1, as in the mathematics. The buffers of in-place functions are always vectors.
2. **An absent control or variable is `nothing`**, in callbacks and as the value of `control(ocp)` and `variable(ocp)`. CTModels passes empty vectors and returns `EmptyControlModel`, `EmptyVariableModel`. With `nothing`, a callback that uses an absent argument fails at once. `control_dimension(ocp)`, `control_name(ocp)` and `control_components(ocp)` still give `0`, `""` and no names; the same holds for the variable.
3. **A pre-model is not a model.** `PreModel <: AbstractModel` holds in CTModels only. A function written for a model cannot receive an incomplete one.
4. **Objects are read with getters.** The fields are internal, and no getter returns a tuple whose positions have a meaning (§4).
5. **The number types are kept.** Bounds are `Float64` in CTModels; in OCM they have the floating-point type of the values given. Fixed times are converted to floating-point numbers, so that `t0=0` gives `0.0`; CTModels keeps the integer.

## 3. Setters

### Accepted by CTModels, rejected by OCM

| Call | Reason | Instead |
| --- | --- | --- |
| `variable!(pre, 0)`: no variable | A variable is there or not: one way to say that there is none. The call also accepted a name that it then dropped. | Do not call `variable!`; a program writes `q > 0 && variable!(pre, q)`. |
| A keyword that the kind of constraint does not use, even equal to `nothing`: `constraint!(pre, :state; rg=1, f=nothing, lb=0)`, `constraint!(pre, :path; f=f, rg=nothing, lb=0)` | Each kind, those of extensions included, states its keywords, and any other one is an error: a misspelt or misplaced keyword is never ignored. An exception for `nothing` would let part of these mistakes through. `rg`, `lb`, `ub` equal to `nothing` are accepted where they have a meaning. | Pass only the keywords of the kind. |
| `codim_f` on a box | Same reason. | Remove it. |
| Bounds that are all infinite | They constrain nothing: a constraint that has no effect is a mistake in the declaration. One component without a finite bound, among others, is accepted. | Remove the constraint. |
| `lb = +Inf`, `ub = -Inf` | No value satisfies them. | |
| A constraint without rows, that is, made of zero scalar inequalities: a box on an empty range (`rg=1:0`), or a function with bounds of length 0 (`lb=Float64[]`) | It constrains nothing, and its label would refer to nothing. It is not written by hand, but a program can generate it, with `rg=1:k` and `k = 0`. | Do not declare it: `k > 0 && constraint!(…)`. |
| `ind0 == indf` | The initial and final times would be the same component of the variable, hence an interval of length 0. | Give each free time its component. |
| An infinite `t0` or `tf` | The horizon is an interval of finite length. | |
| `definition!` called twice | Every setter is called once, so that nothing is overwritten by accident. | `definition!(pre, d; replace=true)` |

The criteria `:min`, `:max`, `:MIN` and `:MAX` are accepted by both.

### Rejected by CTModels, accepted by OCM

1. **Order of the setters.** CTModels asks for the times and the state before the dynamics, the objective and the constraints, and for the variable before the dynamics and the objective. OCM asks only for what a call needs to be checked (the state before a box on the state, the variable before a free time), and `build` checks the whole.
2. **Redefinition**, with `replace=true`, and removal of a declaration.
3. **Labels and kinds given as strings.**

## 4. Getters

| CTModels | OCM | Reason |
| --- | --- | --- |
| `constraint(ocp, label)`: a tuple `(kind, f, lb, ub)`, with the bounds after the merge of the boxes | `constraint(ocp, label)`: the declaration, with the bounds declared. `constraint_rows`, `constraint_bounds` and `constraint_function(ocp, label)` give the kind and the indices, the bounds in the model, and the function | A model is edited from its declarations, which the tuple loses. One getter for each question. |
| `constraint_rows(ocp, label)`: the components of a box are sorted | in the order declared | The order is that of the bounds of `constraint_bounds` and of the values of `constraint_function`. |
| `path_constraints_nl(ocp)` and the like: tuples | blocks, read with `lower_bounds`, `upper_bounds`, `row_labels`, `rows`, `block_function`, `component_indices` | Extensions add kinds of constraints with their own blocks. |
| `expression(ocp)`: an empty block when there is no definition | `nothing` | An empty block is also a possible definition. |
| The expression given to `definition!` is stored itself | a copy | A later change of the expression does not change the problem. |
| `state_dimension(pre)` throws when the state is not declared | `nothing` | The getters of a pre-model give `nothing` for what is not declared. |
| `initial_time_name(ocp)`, `final_time_name(ocp)`: the value of a fixed time, the component of the variable for a free one | `"t0"`, `"tf"` | A name identifies a time point, also in the constraints of extensions, and does not change with its value. The component is `variable_components(ocp)[final_time_index(ocp)]`. |
| `initial_time(ocp, v)` throws when the time is fixed | the fixed time | The same call reads every model. |
| `final_time(ocp, v)` accepts a scalar for a variable of dimension 2 | an error | The dimension is wrong. |
| `final_time(ocp, v)` accepts any `v` that can be indexed | a number or an `AbstractVector` | The length of `v` is checked. |
| Unnamed constraints have a generated label (`gensym`), recognised by `is_unnamed_label(label)` | a readable label, `:path_1`, recognised by `has_default_label(ocp, label)` | The label can be read, printed and used to edit the constraint; the same declarations give equal models. |

## 5. Names

1. **One name for each getter.** The aliases of CTModels are not kept: two names for one function make code harder to read and to search.

   | CTModels | OCM |
   | --- | --- |
   | `is_variable`, `is_nonvariable` | `has_variable`, `!has_variable` |
   | `is_initial_time_fixed`, `is_initial_time_free` | `has_fixed_initial_time`, `has_free_initial_time` |
   | `is_final_time_fixed`, `is_final_time_free` | `has_fixed_final_time`, `has_free_final_time` |
   | `is_mayer_cost_defined`, `is_lagrange_cost_defined` | `has_mayer_cost`, `has_lagrange_cost` |
   | `is_abstractly_defined` | `has_abstract_definition` |
   | `isempty_constraints(ocp)` | `isempty(constraints(ocp))` |
   | `build_model` | `build` |

2. **Types.** `StateModel`, `ControlModel`, `VariableModel` are `StateArgument`, `ControlArgument`, `VariableArgument`; `FixedTimeModel`, `FreeTimeModel`, `TimesModel` are `FixedTime`, `FreeTime`, `TimeRegistry`; `Definition` is `ExpressionDefinition`. The three types of objectives (Mayer, Lagrange, Bolza) are one type, `ObjectiveFunction`, with a list of terms, so that an extension adds a term without a type for each combination. Their getters apply to the model; on the parts, the developer API has `time_value`, `time_index`, `find_term`, `has_term` and `dimension(block)`.
3. **Aliases of Julia types** (`Dimension`, `ctNumber`, `ctVector`, `Time`, `Times`) are not kept: they add nothing to `Int`, `Real` and `AbstractVector`.

## 6. Not in OCM

1. **`hamiltonian`, `pseudo_hamiltonian`.** They belong to the necessary conditions, with a costate, multipliers and sign conventions, not to the description of the problem. They need only the getters, so another package can define them.
2. **`build_examodel`, `get_build_examodel`.** They are about solving: a model of OCM holds nothing about it. The package that solves keeps its own data next to the model.

## 7. Exceptions

OCM has its own exceptions, with the fields `reason`, `suggestion` and `context` (CTModels: those of CTBase, with also `msg`, `got`, `expected`). `IncorrectArgument` is for a wrong argument, `PreconditionError` for a call that the state of the problem does not allow, `InconsistentModel` for declarations that do not fit together, found by `build`, which reports all of them at once.

| Case | CTModels | OCM |
| --- | --- | --- |
| `build` of an incomplete pre-model, or with rows of the dynamics missing | `PreconditionError`, for the first problem | `InconsistentModel`, for all |
| boxes with an empty intersection | `IncorrectArgument` | `InconsistentModel` |
| no bound given | `PreconditionError` | `IncorrectArgument` |
| pieces of dynamics that overlap | `PreconditionError` | `IncorrectArgument` |
| unknown label | `IncorrectArgument` | `PreconditionError` |
| unknown kind of constraint, before the state is declared | `PreconditionError` | `IncorrectArgument` |
| a getter on a type of model that does not implement it | `PreconditionError` ("this problem has no Mayer cost") | `MethodError` |
| wrong combination of keywords in `time!`, without variable | `PreconditionError` | `IncorrectArgument` |

The text of the messages, of the warnings and of the display also differs.

## 8. New, or better, in OCM

1. **A model can be edited.** `PreModel(ocp)` reopens it; `rebuild`, `add_constraint`, `update_constraint` and `remove_constraint` give a new model. `@update` and `@update!` do the same with statements of the abstract syntax. In CTModels, the problem is written again.
2. **All the errors at once.** `validate` lists the inconsistencies of a pre-model without building it, and `build` reports all of them, each with a suggestion; CTModels stops at the first one.
3. **More mistakes are found**: misplaced keywords, constraints without effect, equal indices of free times, infinite times, wrong lengths of the variable (§3, §4).
4. **The order of the setters is free**, and a declaration can be replaced.
5. **Extensions, without a change in OCM**: new arguments, kinds of constraints, cost terms and forms of dynamics, by new types and methods. CTModels has a fixed list of each.
6. **Interior time points** (`time_point!`), besides the initial and final times.
7. **Models can be compared**: equality and hash.
8. **Readable labels** for unnamed constraints, and one getter for each question instead of tuples.
9. **The number types are kept**, for instance `Float32` or `BigFloat` bounds.
10. **Callbacks as in the mathematics**: scalars in dimension 1, `nothing` for what is absent. `TestKit.check_conventions` checks the callbacks of a problem.
11. **A package that reads models can refuse what it does not handle**: `check_supported` lists the members of a model outside its scope, extensions included.
12. **All the callbacks can be transformed at once**, with `map_functions`.
13. **Nothing about solving**, and no dependency on the packages of control-toolbox: any package can read a model.
14. **The definition follows the problem.** A problem written with `@def` keeps its statements, and drops those that an edit has made obsolete; `expression(ocp)` gives a block made of them, which defines the same problem when no part comes from the functional API (`has_complete_definition(ocp)`), and the display shows the formulas. In CTModels, the definition is the block as written, whatever happens next.
15. **Dynamics and box constraints on any set of components**: `dynamics!(pre, [1, 3], f!)`, `constraint!(pre, :state; rg=[1, 3], …)`, in any order. CTModels accepts ranges only; a subset of coordinates has no reason to be regular.
16. **Quantum models** (`docs/src/quantum.md`, submodule `OptimalControlModels.Quantum`), which CTModels does not have: a complex state on a product of sites (`quantum_state!`), a Hamiltonian given by its local terms, functionals of the state as costs, an integral cost without the state (`input`), and constraints of kinds `:input`, `:static` and `:point`. Reason: the structure of these problems is lost when they are written with a real state and one function. These parts need a quantum state, and change nothing for a `Model`.

## 9. Abstract syntax: differences with CTParser.jl

The macro `@def` of OCM reads the syntax of CTParser.jl (v0.9.7), and was written from a blank page. It only calls the setters, and uses no `eval`. Initial guesses (`@init`) and the generation of ExaModels code are not in OCM.

### What was checked

1. **Replay.** Three test files of CTParser run on OCM (`test/ctparser`): those on the functional backend, and the part of `test_control_zero.jl` without `@init` nor ExaModels.

   | File | Assertions | Pass on OCM |
   | --- | ---: | ---: |
   | `test_onepass_fun.jl`: the syntax | 647 | **623** |
   | `test_onepass_fun_bis.jl`: mostly internals and messages | 376 | 87 |
   | `test_control_zero.jl`, in part | 15 | 13 |

   `test_hygiene.jl` mixes `@def` with `@init` and ExaModels in the same modules: its assertions on `@def` are written again in `test/test_abstract.jl`.

2. **Collection.** The 22 problems of OptimalControlProblems.jl written with `@def` are all parsed, without a change. Their 41 versions are evaluated, and the 19 problems that have two versions give the same values in both.

3. **Tests of the syntax**, at each run of the test suite (`test/ctparser/coverage.jl`): the components and ranges of CTParser pull request 251, in every place where they can be written; the formulas and problems of `test_onepass_exa.jl` and `test_dynamics_exa.jl`, for their syntax only, since nothing is discretised nor solved; one case for each issue on the syntax (below). The blocks of these files were also all read by OCM, by hand: the only valid one that is rejected uses `PRAGMA`.

The 315 assertions that do not pass:

| Assertions | What they check | Why they do not pass |
| ---: | --- | --- |
| 184 | Internal functions and types of CTParser (`p_dynamics!`, `ParsingInfo`, `__throw`, …) | The internals differ. |
| 68 | The text of messages | OCM has its own; the suggestions of CTParser that were better were adopted. |
| 14 | Names of the generated functions | In OCM, the function shows its statement. |
| 10 | The trace of the parser (`log=true`, or a last argument `true`) | The display of the model shows what was understood. |
| 9 | `1 ≤ x₂(t)` is rejected | Accepted (below). |
| 7 | Choice of the backends | There is one translation, to the setters. |
| 6 | An alias that mixes `y₁(0)` or `y₁(t)` with an untimed `y₄`, then evaluated at another time | Rejected when the problem is defined; with CTParser, the function fails when it is called. |
| 5 | Values and allocations, read from a tuple of functions | OCM has constraint blocks (§2); the same properties are tested in `test/test_abstract.jl`. |
| 3 | `1 + 2 + ∫(…)` and `∫(…) / 2` are rejected | Accepted (below). |
| 2 | `aa(s)` with `aa = y₁(s)` fails when called | Accepted: the alias is already evaluated at `s`. |
| 2 | A vector literal of the wrong length fails when called | Rejected when the problem is defined. |
| 2 | Dynamics with missing rows: `PreconditionError` | `InconsistentModel` (§7). |
| 2 | The control declared after the dynamics is rejected | The order is free. |
| 1 | `PRAGMA(…)` | Not kept: a block declares a problem, and runs nothing. |

### Issues of CTParser

The open issues on the syntax, on 2026-12-07. The others are about ExaModels, discretisation, GPU, initial guesses or the internals of CTParser.

| Issue | In OCM |
| --- | --- |
| 22: `ẋ₁(t) == …`, `q̇(t) == …` | Accepted. |
| 31: check of the factors of an integral | A factor that depends on the time or on the state is an error. |
| 32: incremental definition | `@update`, `@update!`. |
| 125, 138: definition in a function, world age | A block can be in a function, with its arguments; no `eval`. |
| 260: components and ranges, `x[1:end]`, `x[1:n]`, `ẋ[1:3](t)` | Accepted everywhere. |
| 400: scalar bound on a vector | An error: one bound for each component, `x(t) ≤ [1, 1]`. For a formula, such as `x(1) - x(0) ≤ 0`, the length is known only when the function is called, and the error comes then, with the statement. |
| 401: bound that depends on the problem | Settled: `1 ≤ x₂(t)` is accepted, and `x₁(t) ≤ u(t)` is an error, which gives the form to write, `x₁(t) - u(t) ≤ 0`. |
| 402, 403: `R²¹`, `x₁₂` with a symbolic dimension | Accepted. |
| 1, 29, 30, 181, 290, 385: interior points, several phases, loss regions, bounds in the declarations, declarations in one line, matrices, brackets | Not in OCM; later extensions, `PLAN-abstract.md` §9. The penalisation and the symbolic reduction of 290 transform a problem: they belong to other packages. |

### Accepted by OCM only

1. **Any order**, for the declarations and for the aliases.
2. **`1 ≤ x₂(t)`**, read as `x₂(t) ≥ 1`: there is no other meaning.
3. **A cost with any number of terms**, without added parentheses, with several integrals, and with a constant factor or divisor on each.
4. **`ẋ₁(t) == …`, `q̇(t) == …`** for a component, and dynamics on any set of components, `∂(x[[1, 3]])(t) == …`.
5. **`x₁₂` with a symbolic dimension, and `R²¹`**: the names of the components are those of the model, without a limit.
6. **Fixed times by value**: after `t ∈ [t0, 1], time` with `t0 = 0`, both `x(t0)` and `x(0)` are the initial state. A variable that is not in the declaration of the time is not a time, even when it has the right value. CTParser compares the text.
7. **Local names**: those of a comprehension, of an anonymous function or of a `let` hide the names of the problem, as in Julia.
8. **`$a`** for a value of the user whose name is one of the problem.
9. **Updates**: `@update`, `@update!` and the marks `replace` and `remove` (§8).

### Accepted by CTParser only

| Form | Reason | Instead |
| --- | --- | --- |
| `@def ocp begin … end` | An assignment hidden in a macro. | `ocp = @def begin … end` |
| `@def … true`, `log=true` | The display of the model shows what was understood. | `ocp` |
| `PRAGMA(…)` | A block declares a problem. | Code outside the block |
| An alias with a name of the problem: `tf = 2` when `tf` is the variable | It hides the name everywhere, and is most likely a slip for `tf == 2`. | `tf == 2`, or another name for the alias |
| `replace` or `remove` after the expression of an alias: `a = b, replace` | These words are the marks of an update, and an alias is local to its block. | `a = b`, or `a = (b, $replace)` |
| `operator` or `operators` after the expression of an alias: `a = b, operator` | These words declare the operators of a quantum problem (`docs/src/quantum.md`). | `a = (b, $operator)`, or another name |

### Errors

All the errors of a block are reported at once, in a `ParsingError`, with the file and the line of each statement; CTParser stops at the first one. They are thrown when the block is run, not when the macro is expanded, since the names of the problem are known then. More mistakes are found when the problem is defined: components out of range, literals of the wrong length, a state at a time that is not an end point.
