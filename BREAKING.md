# Breaking Changes

This file lists the breaking changes of OptimalControlModels, with the code to change. The other changes are in [CHANGELOG.md](CHANGELOG.md).

## Breaking changes (Unreleased)

Three inputs that 0.1.0 accepted with another meaning than the one intended are now refused, and an expression is no longer a definition.

- **`@def` and `@update` refuse a cost, or a part of it outside the integral, that reads nothing of the problem**, such as `tf → min` where `tf` is not declared and has a value outside the block: the cost was then a constant. For a free final time, declare `tf ∈ R, variable`; for a constant, write `$tf → min`. A literal (`0 → min`) and `∫(1) → min` are unchanged.
- **`@def` and `@update` refuse a side of a constraint that is itself a relation**, such as `(0 ≤ x₁(t)) ≤ 1`, which compared a Boolean with 1 and always held. Write `0 ≤ x₁(t) ≤ 1`. A condition inside a formula (`ifelse(t ≤ 1, …, …)`) is unchanged.
- **`Quantum.update_hamiltonian_term!` requires `sites` with a new matrix for a term on several sites.** The sites are stored sorted, and the matrix was read in this order, not in that of the declaration. `update_hamiltonian_term!(pre, :zx; matrix=kron(Z, X))` becomes `update_hamiltonian_term!(pre, :zx; sites=(2, 1), matrix=kron(Z, X))`, where `sites` is the order of the factors of `kron`. Terms on one site are unchanged.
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

- **The functions made by `@def` are no longer plain data** (`isbits`): each holds the text of its statement, which was a parameter of its type. Calling them is unchanged. Code that needs plain data, such as a function given as it is to a GPU kernel, writes the problem with the functional API, whose functions are kept as they are given.
- **Domain interface** (for the maintainers of a fork with a domain submodule): the text of a statement is a `String`, where it was a `Symbol` or a `Val`. No name changes.

| Before | After |
| :--- | :--- |
| `Resolution.checked_values(::MyState, f, statement::Symbol)` | `Resolution.checked_values(::MyState, f, statement::String)` |
| `Resolution.write_values!(r, y::MyValue, w)`, `w` a `Val` | `Resolution.write_values!(r, y::MyValue, statement)`, `statement` a `String` |
| `Resolution.length_error(n, m, Val(W))` | `Resolution.length_error(n, m, statement)` |
| `function (p::MyFunction{W})(r, v, ext...) where {W}`, for a type made by `Resolution.@statement_function` | `function (p::MyFunction)(r, v, ext...)`, with `p.statement` for the text |

## Non-breaking note (Unreleased)

- **Domain interface** (for the maintainers of a fork with a domain submodule): four hooks are added, and nothing is renamed or removed (the arguments that change are above). No migration required for a domain whose state is seen by the callbacks as a number or a vector of length `dimension(state)`. A domain whose state has another shape adds `Basics.value_size(a::MyState) = (n, k)`; its dynamics, costs and constraints are then called with values of this size by `computed_violation` and `TestKit.check_solution` (a domain whose callbacks take `vec(X)` does not add it, and its solutions hold `vec(X)`); one whose callbacks have a shape of their own adds a method of `Solutions.arguments_along` or `Solutions.arguments_at_ends`, without which the violation of its constraints is not computed; one whose model holds the initial value of the state adds `TestKit.known_initial_state(ocp)`.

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
