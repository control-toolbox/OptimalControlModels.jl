# Breaking Changes

This file lists the breaking changes of OptimalControlModels, with the code to change. The other changes are in [CHANGELOG.md](CHANGELOG.md).

## Breaking changes (0.4.0)

The multipliers of the constraints in a `Solution` have one value per row of the constraint block. A problem and a model are unchanged, and so are the costate and ``p^0``.

| Row | Before | After |
| :--- | :--- | :--- |
| `cl ≤ c`, one finite bound | `lower ≥ 0` | the same value |
| `c ≤ cu`, one finite bound | `upper ≥ 0` | the same value |
| `cl ≤ c ≤ cu`, two finite bounds | `lower ≥ 0` and `upper ≥ 0` | `upper - lower`: positive at the upper bound, negative at the lower one |
| `c = cl = cu` | `equality` | `-equality`: **the sign changes** |

- **`multipliers(sol, kind)` and `multiplier(sol, label)` give a trajectory or a vector**, not a `NamedTuple`: `.lower`, `.upper` and `.equality` are to be removed.
- **`Solution` takes the same form**, and refuses the former one.
- **`(;)`, for multipliers that are all zero, becomes `0`.**

```julia
# before
sol = Solution(ocp; …, multipliers=(
    control=(lower=t -> max(t - 1, 0.0), upper=t -> max(1 - t, 0.0)),   # -1 ≤ u(t) ≤ 1
    boundary=(equality=[-1.0, -1.0, 1.0, -1.0],),
    variable=(;),
))
multiplier(sol, :u_box).upper(0.5)      # 0.5

# after
sol = Solution(ocp; …, multipliers=(
    control=t -> 1 - t,
    boundary=[1.0, 1.0, -1.0, 1.0],
    variable=0,
))
multiplier(sol, :u_box)(0.5)            # 0.5
```

## Non-breaking note (0.3.2)

- **No migration required.**
- **Domain interface** (for the maintainers of a fork with a domain submodule): two hooks, `Editing.time_issues` and `Solutions.label_parts`, and a helper, `Times.on_point`, are added, and nothing is renamed or removed. The defaults keep the former behaviour, so a domain has nothing to change.

## Non-breaking note (0.3.1)

- **No migration required** for a problem, a model or a solution. CTBase 0.30.22 or later, in the series 0.30, is now required.
- **Text of two errors**: that of an unknown kind of constraint names the kinds of OptimalControlModels only, and `multipliers(sol, kind)` says that the model has no constraint of this kind. A trajectory is displayed on one line.
- **Types of the developer API**: `QuantumState`, `BoxBlock`, `NonlinearBlock` and `PointBlock` have new type parameters, the last ones. Signatures and tests with the former parameters, and the usual constructors, are unchanged; only a constructor call that writes all the parameters has to add the new ones. The functions of a `PointBlock` are in a `NamedTuple` instead of a `Dict`: `block_function(block, label)` gives one of them, as before.
- **Domain interface** (for the maintainers of a fork with a domain submodule): three hooks are added, `Editing.has_plain_bounds`, `Editing.has_plain_fields` and `Solutions.has_plain_arguments`, and nothing is renamed or removed. Their default is `false`, so a domain has nothing to change.

## Breaking changes (0.3.0)

The exceptions and the traits are those of [CTBase.jl](https://github.com/control-toolbox/CTBase.jl). A problem written with `@def` or with the setters is unchanged; what changes is the code that reads an error or a trait.

- **The field `reason` of the exceptions and of `Issue` is now `msg`.** `e.reason` becomes `e.msg`, for `IncorrectArgument`, `NotImplemented`, `ParsingError`, `InconsistentModel`, `InconsistentSolution`, `PreconditionError` and for the issues of `validate(pre)` and of `e.issues`. Take care with `PreconditionError`, which has in CTBase a field `reason` with another meaning (why the call is refused, optional): `e.reason` then gives `nothing`, without an error.
- **An optional field that is not given is `nothing`, not `""`** (`suggestion`, `context`, `got`, `expected`, `required_method`).

```julia
# before
isempty(e.suggestion) || println(e.suggestion)
[i.reason for i in validate(pre)]

# after
isnothing(e.suggestion) || println(e.suggestion)
[i.msg for i in validate(pre)]
```

- **`OCMException` is removed**: `e isa OCMException` becomes `e isa CTException`, which is exported. `CTException` is also the supertype of the errors of the other packages that use CTBase.
- **The constructors take `String`s**, and no positional form with all the fields: `IncorrectArgument(SubString("…"))` becomes `IncorrectArgument(string(…))`, and `context=:name` becomes `context="name"`. `ParsingError(issues)` becomes `ParsingError("…"; issues)`.
- **The text displayed for an error changes**: code that compares it reads the fields instead.
- **`time_dependence`, `control_dependence`, `variable_dependence` and `parameter_dependence` return a type**, for a model, a model type or a pre-model. The predicates on a model (`is_autonomous(ocp)`, `has_control(ocp)`, …) are unchanged; they do not apply to what these functions return.

```julia
# before
time_dependence(ocp) === Autonomous()
f(ocp) = f(ocp, time_dependence(ocp))
f(ocp, ::Autonomous) = …
is_autonomous(time_dependence(ocp))

# after
time_dependence(ocp) === Autonomous
f(ocp) = f(ocp, time_dependence(ocp))
f(ocp, ::Type{Autonomous}) = …
is_autonomous(ocp)
```

- **An extension argument that is a parameter returns the type**: `parameter_dependence(::MyParameter) = WithParameter()` becomes `parameter_dependence(::MyParameter) = WithParameter`. `build` refuses the old form.
- **`NoVariable` and `WithVariable` are displayed as `Fixed` and `NonFixed`**, their names in CTBase, for example in the type of a model.
- **An array of the wrong size given to a function of a quantum model throws a `DimensionMismatch`**, instead of an `IncorrectArgument`: the dynamics, the function of `hamiltonian_coefficients`, `gate_infidelity`, `transfer_infidelity`, `expectation` and the functionals. `e isa IncorrectArgument` becomes `e isa DimensionMismatch`.
- **Domain interface** (for the maintainers of a fork with a domain submodule): the methods of `Models.time_dependence`, `Models.control_dependence`, `Models.variable_dependence` and `Models.parameter_dependence` for its model return the type (`= TD` instead of `= TD()`; the predicates refuse the old form), and the field `declared_time_dependence` of its model has the type `Union{Nothing,Type{<:TimeDependence}}`. An error in a function that a GPU kernel may call is a `DimensionMismatch` with a `LazyString`.

## Breaking changes (0.2.0)

Inputs that 0.1.0 accepted, with another meaning than the one intended or with an error when the functions are called, are now refused, and an expression is no longer a definition.

- **`@def` and `@update` refuse a cost, or a part of it outside the integral, that reads nothing of the problem**, such as `tf → min` where `tf` is not declared and has a value outside the block: the cost was then a constant. For a free final time, declare `tf ∈ R, variable`; for a constant, write `$tf → min`. A literal (`0 → min`) and `∫(1) → min` are unchanged.
- **`@def` and `@update` refuse a side of a constraint that is itself a relation**, such as `(0 ≤ x₁(t)) ≤ 1`, which compared a Boolean with 1 and always held. Write `0 ≤ x₁(t) ≤ 1`. A condition inside a formula (`ifelse(t ≤ 1, …, …)`) is unchanged.
- **`Quantum.update_hamiltonian_term!` requires `sites` with a new matrix for a term on several sites.** The sites are stored sorted, and the matrix was read in this order, not in that of the declaration. `update_hamiltonian_term!(pre, :zx; matrix=kron(Z, X))` becomes `update_hamiltonian_term!(pre, :zx; sites=(2, 1), matrix=kron(Z, X))`, where `sites` is the order of the factors of `kron`. Terms on one site are unchanged.
- **`@def` and `@update` refuse a cost that is a vector**, such as `x(1) → min` or `∫(x(t)) → min` with a state of dimension 2: when the block is run if the expression shows its length, otherwise with a `DimensionMismatch` when the function is called (`2x(1) → min`). Write a number: `x₁(1) → min`, `∫(sum(abs2, x(t))) → min`; a vector with one entry, `x[1:1](1)`, becomes `x[1](1)`. The functions given to `objective!` are unchanged.
- **`@def` and `@update` refuse the names of values of Julia** (`Inf`, `NaN`, `nothing`, `missing`, `true`, `false`) for an argument, a component or a label: `Inf ∈ R, variable` declared a variable that no formula could read. Choose another name.
- **`build` refuses a `:static` constraint without variable, and an `:input` constraint without control nor variable** (quantum models), whose function was called with `nothing`. Remove the constraint, or declare the argument. A problem with extension arguments is unchanged.
- **The label given to a local operator with several parts is taken** (quantum models): after `hamiltonian_term!(pre, P, a; label=:zz)`, which gives the terms `:zz_1` and `:zz_2`, another term cannot have the label `:zz`, and the reverse. Choose another label.
- **`definition!(pre, ::Expr)` and `ExpressionDefinition` are removed, and `definition!` is no longer exported.** A problem written with `@def` has its definition without any call, and is unchanged. A parser that targets the functional API stores a definition of its own type, with the qualified name:

```julia
# before
definition!(pre, ex)

# after
struct MyDefinition <: OptimalControlModels.AbstractDefinition
    expr::Expr
end
Base.copy(d::MyDefinition) = MyDefinition(deepcopy(d.expr))
Base.:(==)(a::MyDefinition, b::MyDefinition) = a.expr == b.expr
Base.hash(d::MyDefinition, h::UInt) = hash(d.expr, hash(:MyDefinition, h))
OptimalControlModels.expression(d::MyDefinition) = deepcopy(d.expr)
OptimalControlModels.definition_text(d::MyDefinition) = string(d.expr)   # display

OptimalControlModels.definition!(pre, MyDefinition(deepcopy(ex)))
```

## Non-breaking note (0.2.0)

- **Domain interface** (for the maintainers of a fork with a domain submodule): four hooks are added, and nothing is renamed or removed. No migration required for a domain whose state is seen by the callbacks as a number or a vector of length `dimension(state)`. A domain whose state has another shape adds `Basics.value_size(a::MyState) = (n, k)`; its dynamics, costs and constraints are then called with values of this size by `computed_violation` and `TestKit.check_solution` (a domain whose callbacks take `vec(X)` does not add it, and its solutions hold `vec(X)`); one whose callbacks have a shape of their own adds a method of `Solutions.arguments_along` or `Solutions.arguments_at_ends`, without which the violation of its constraints is not computed; one whose model holds the initial value of the state adds `TestKit.known_initial_state(ocp)`. A helper is added, `Resolution.scalar_value(y, Val(W))`: a domain with a function of its own for a cost (`@statement_function`) calls it on the value, so that a vector is refused.

## Non-breaking note (0.1.0)

- **First release**: there is no earlier stable version, so nothing breaks. No migration required.

The changes below alter the behaviour of the beta versions (v0.0.x) only. **No breaking change** for a stable version; the code to change is given for users of the betas.

- **Missing methods of an extension interface** throw a `NotImplemented` instead of an `IncorrectArgument`. Code that catches them changes `e isa IncorrectArgument` into `e isa NotImplemented` (or `e isa OCMException` for both).
- **`IncorrectArgument` has five fields**: `reason`, `got`, `expected`, `suggestion`, `context`. The keyword constructor `IncorrectArgument(reason; suggestion, context)` is unchanged; a call of the positional constructor with three strings becomes `IncorrectArgument(reason; suggestion, context)`.
- **Display of autonomous problems**: the functions no longer show the time, `f(x(t), u(t))` instead of `f(t, x(t), u(t))`. Code that compares displayed text updates the expected strings; the callbacks themselves still take `t`.
- **Domain interface** (for the maintainers of a fork with a domain submodule): the internal names of the core below lose their `_`. Rename them in `src/<Domain>/`, for example `using ..PreModels: _check_once` becomes `using ..PreModels: check_once`, and `Resolution._fail(...)` becomes `Resolution.fail_resolution(...)`. A domain lists what it takes from the internal modules `Syntax`, `Resolution`, `Definitions` and `Abstract` (`using ..Resolution: resolve, constant`), and uses only the names of `OptimalControlModels.DOMAIN_INTERFACE` besides the public API.

| Module | Before | After |
| :--- | :--- | :--- |
| `Abstract` | `_bound` | `resolved_bound` |
| `Abstract` | `_check_derivatives` | `check_derivatives` |
| `Abstract` | `_constraint!` | `statement_constraint!` |
| `Abstract` | `_declare!` | `declare_statement!` |
| `Abstract` | `_formula` | `resolved_formula` |
| `Abstract` | `_is_outside` | `is_outside` |
| `Abstract` | `_sides` | `split_sides` |
| `Arguments` | `_SUBSCRIPTS` | `SUBSCRIPTS` |
| `Arguments` | `_subscript` | `subscript` |
| `Constraints` | `_eltype` | `bounds_eltype` |
| `Constraints` | `_function_bounds` | `function_bounds` |
| `Constraints` | `_range` | `checked_range` |
| `Definitions` | `_current` | `current_argument` |
| `Definitions` | `_records` | `statement_records` |
| `Definitions` | `_symbols!` | `symbols!` |
| `Display` | `_argument_line` | `argument_line` |
| `Display` | `_bounds_text` | `bounds_text` |
| `Display` | `_count` | `count_text` |
| `Display` | `_cs` | `component_strings` |
| `Display` | `_fmt` | `number_text` |
| `Display` | `_function_name` | `function_name` |
| `Display` | `_rows_text` | `rows_text` |
| `Display` | `_superscript` | `superscript` |
| `Models` | `_callbacks` | `collect_callbacks` |
| `Models` | `_has_time` | `has_time` |
| `Models` | `_number_type` | `number_type` |
| `Models` | `_term_or_throw` | `term_or_throw` |
| `Models` | `_value` | `constraint_value` |
| `PreModels` | `_check_declared` | `check_declared` |
| `PreModels` | `_check_name` | `check_name` |
| `PreModels` | `_check_new_names` | `check_new_names` |
| `PreModels` | `_check_once` | `check_once` |
| `PreModels` | `_copy_declarations` | `copy_declarations` |
| `Resolution` | `_call` | `call_reported` |
| `Resolution` | `_fail` | `fail_resolution` |
| `Resolution` | `_length_error` | `length_error` |
| `Resolution` | `_means` | `meaning_of` |
| `Resolution` | `_names_of_problem` | `names_of_problem` |
| `Resolution` | `_same_time` | `same_time` |
| `Resolution` | `_time_name` | `time_variable_name` |
| `Resolution` | `_write!` | `write_values!` |
| `Syntax` | `_base` | `base_name` |
| `Syntax` | `_capture` | `capture_expr` |
| `Syntax` | `_close_end` | `close_end` |
| `Syntax` | `_components` | `read_components` |
| `Syntax` | `_derivative` | `derivative_of` |
| `Syntax` | `_explicit_keyword` | `explicit_keyword` |
| `Syntax` | `_fail` | `fail_syntax` |
| `Syntax` | `_is_role` | `is_role_word` |
| `Syntax` | `_iscall` | `is_call` |
| `Syntax` | `_no_interpolation` | `no_interpolation` |
| `Syntax` | `_open_end` | `open_end` |
| `Syntax` | `_show_interpolated` | `show_interpolated` |
| `Syntax` | `_slot!` | `slot!` |
| `Syntax` | `_small!` | `small!` |
| `Syntax` | `_strip` | `strip_expr` |
| `Syntax` | `_strip_block` | `strip_block` |
| `Syntax` | `_word_after` | `word_after` |
| `TestKit` | `_samples` | `samples` |
| `TestKit` | `_term_name` | `term_name` |
| `TestKit` | `_try` | `try_check` |
| `Times` | `_renamed` | `renamed_points` |

- **`QuantumSyntax.expression`** is no longer exported: write `QuantumSyntax.expression(n)`.
