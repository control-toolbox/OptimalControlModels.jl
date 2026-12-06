**Differences with CTModels.jl**

This file lists what differs between OptimalControlModels.jl (OCM) and the part of CTModels.jl (v0.21.4) that describes problems, and why. It is meant for the packages that move from CTModels to OCM, CTParser.jl first. Solutions, initial guesses, plots and serialisation are outside OCM, and are not listed.

The rule: OCM does what is clean and safe for OCM. A feature of CTModels is kept when it is useful in itself, never for compatibility alone. Every difference is listed here with its reason, and tested in `test/ctmodels/differences.jl` when it can be. `test/ctmodels/names.jl` gives the place in OCM of each name exported by CTModels.

## 1. Conventions

1. **Arguments of dimension 1 are scalars in callbacks.** CTModels passes vectors of length 1. OCM passes `x`, not `[x]`, for a state, a control or a variable of dimension 1, as in the mathematics. The buffers of in-place functions are always vectors.
2. **An absent control or variable is `nothing`**, in callbacks and as the value of `control(ocp)` and `variable(ocp)`. CTModels passes empty vectors and returns `EmptyControlModel`, `EmptyVariableModel`. With `nothing`, a callback that uses an absent argument fails at once. `control_dimension(ocp)`, `control_name(ocp)` and `control_components(ocp)` still give `0`, `""` and no names; the same holds for the variable.
3. **A pre-model is not a model.** `PreModel <: AbstractModel` holds in CTModels only. A function written for a model cannot receive an incomplete one.
4. **Objects are read with getters.** The fields are internal, and no getter returns a tuple whose positions have a meaning (§3).
5. **The number types are kept.** Bounds are `Float64` in CTModels; in OCM they have the floating-point type of the values given. Fixed times are converted to floating-point numbers, so that `t0=0` gives `0.0`; CTModels keeps the integer.

## 2. Setters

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

### Rejected by CTModels, accepted by OCM

1. **Order of the setters.** CTModels asks for the times and the state before the dynamics, the objective and the constraints, and for the variable before the dynamics and the objective. OCM asks only for what a call needs to be checked (the state before a box on the state, the variable before a free time), and `build` checks the whole.
2. **Redefinition**, with `replace=true`, and removal of a declaration.
3. **Labels and kinds given as strings.**

## 3. Getters

| CTModels | OCM | Reason |
| --- | --- | --- |
| `constraint(ocp, label)`: a tuple `(kind, f, lb, ub)`, with the bounds after the merge of the boxes | `constraint(ocp, label)`: the declaration, with the bounds declared. `constraint_rows`, `constraint_bounds` and `constraint_function(ocp, label)` give the kind and the indices, the bounds in the model, and the function | A model is edited from its declarations, which the tuple loses. One getter for each question. |
| `constraint_rows(ocp, label)`: the components of a box are sorted | in the order declared | The order is that of the bounds of `constraint_bounds` and of the values of `constraint_function`. |
| `path_constraints_nl(ocp)` and the like: tuples | blocks, read with `lower_bounds`, `upper_bounds`, `row_labels`, `rows`, `block_function`, `component_indices` | Extensions add kinds of constraints with their own blocks. |
| `expression(ocp)`: an empty block when there is no definition | `nothing` | An empty block is also a possible definition. |
| `state_dimension(pre)` throws when the state is not declared | `nothing` | The getters of a pre-model give `nothing` for what is not declared. |
| `initial_time_name(ocp)`, `final_time_name(ocp)`: the value of a fixed time, the component of the variable for a free one | `"t0"`, `"tf"` | A name identifies a time point, also in the constraints of extensions, and does not change with its value. The component is `variable_components(ocp)[final_time_index(ocp)]`. |
| `initial_time(ocp, v)` throws when the time is fixed | the fixed time | The same call reads every model. |
| `final_time(ocp, v)` accepts a scalar for a variable of dimension 2 | an error | The dimension is wrong. |
| Unnamed constraints have a generated label (`gensym`), recognised by `is_unnamed_label(label)` | a readable label, `:path_1`, recognised by `has_default_label(ocp, label)` | The label can be read, printed and used to edit the constraint; the same declarations give equal models. |

## 4. Names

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

## 5. Not in OCM

1. **`hamiltonian`, `pseudo_hamiltonian`.** They belong to the necessary conditions, with a costate, multipliers and sign conventions, not to the description of the problem. They need only the getters, so another package can define them.
2. **`build_examodel`, `get_build_examodel`.** They are about solving: a model of OCM holds nothing about it. The package that solves keeps its own data next to the model.

## 6. Exceptions

OCM has its own exceptions, with the fields `reason`, `suggestion` and `context` (CTModels: those of CTBase, with also `msg`, `got`, `expected`). `IncorrectArgument` is for a wrong argument, `PreconditionError` for a call that the state of the problem does not allow, `InconsistentModel` for declarations that do not fit together, found by `build`, which reports all of them at once.

| Case | CTModels | OCM |
| --- | --- | --- |
| `build` of an incomplete pre-model, or with rows of the dynamics missing | `PreconditionError`, for the first problem | `InconsistentModel`, for all |
| boxes with an empty intersection | `IncorrectArgument` | `InconsistentModel` |
| no bound given | `PreconditionError` | `IncorrectArgument` |
| pieces of dynamics that overlap | `PreconditionError` | `IncorrectArgument` |
| unknown label | `IncorrectArgument` | `PreconditionError` |
| wrong combination of keywords in `time!`, without variable | `PreconditionError` | `IncorrectArgument` |

The text of the messages, of the warnings and of the display also differs.

## 7. Only in OCM

Reopening and editing a model (`PreModel(ocp)`, `rebuild`, `add_constraint`, `update_constraint`, `remove_constraint`), `validate`, equality and hash of models, interior time points, and extensions: new arguments, kinds of constraints, cost terms and forms of dynamics.
