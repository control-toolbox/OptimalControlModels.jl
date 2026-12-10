# Developer guide

The extension interfaces are public but not exported: they are reached as
`OptimalControlModels.Constraints.declare`, and so on. Each family (argument kinds,
dynamics forms, cost terms, constraint kinds, definitions) is an abstract type whose
concrete subtypes come with methods; core code never lists the members of a family, so a
new member is new types and methods, in a new file or another package.

## Adding a constraint kind: interior-point constraints

An interior-point constraint bounds a function of the state at a time point ``\tau``
between the initial and final times,

```math
l \le h\bigl(x(\tau), v\bigr) \le u,
```

where ``\tau`` is fixed or free (a component of the variable). Time points are declared
with `time_point!(pre, name; t)` or `time_point!(pre, name; ind)`, and constraints refer
to them by name.

The kind below is defined outside the package; no file of OptimalControlModels is edited.
It implements the methods of the [kind interface](spec.md#Constraint-kind-interface):

1. `constraint_kind(::Val{:interior})`, `kind_symbol`, `requires`, `signature`: the
   symbol, the requirements and the callback shape `h!(val, xτ, v)`, a new shape. The
   symbol is a global name, shared by every package loaded: choose it with care;
2. `accepted_keywords`, the keywords of `constraint!` for this kind (core rejects the
   others, so `declare` only receives these), a declaration type, and `declare` (with
   the helper `check_bounds` for the bounds) and `declaration_keywords`, used by
   `update_constraint!`. Equality, hash and copy of the declaration are generic, field by
   field; a declaration type whose constructor is not the default one adds `copy`. The
   declaration holds a callback, so it also adds `map_functions(w, d)`, which returns it
   with `w(f)` in place of `f` (used by `map_functions(w, ocp)`; without it, that call
   throws a `NotImplemented` rather than leaving the callback untouched);
3. `kind_issues`, the inconsistencies found by `build` and `validate` once the
   requirements are met (here: a time point that does not exist);
4. a block type, `assemble` and `empty_block`: unlike the path constraints, the
   functions are not stacked, since each label is evaluated at its own time point;
5. `show_math(io, kind, block, names)` (in `OptimalControlModels.Display`), for the
   display, with the names of the problem read from `names` by `argument_name`.

`requires`, `kind_issues` and `show_math` have defaults (no requirement, no issue, the
name of the block type); a required method that is missing is reported by a
`NotImplemented` that names it in its field `required_method`. A type added by an extension to another family (an
argument, a cost term, a dynamics form) should also define `==` and `hash`, so that the
round trip `build(PreModel(ocp)) == ocp` holds.

```julia
<!-- INTERIOR_POINT_CODE -->
```

With this module loaded, the new kind is used like the built-in ones:

```@example dev
using OptimalControlModels
include(joinpath(
    pkgdir(OptimalControlModels),
    "test", "extensions", "InteriorPointConstraints.jl",
))

pre = PreModel()
variable!(pre, 2, "w", ["tf", "τ"])
time!(pre; t0=0, indf=1)
time_point!(pre, :t1; t=0.5)
time_point!(pre, "τ"; ind=2)
state!(pre, 2)
control!(pre, 1)
dynamics!(pre, (dx, t, x, u, v) -> (dx[1] = x[2]; dx[2] = u; nothing))
objective!(pre, :min; mayer=(x0, xf, v) -> v[1])
constraint!(
    pre, :interior; time=:t1,
    f=(val, xτ, v) -> (val[1] = xτ[1]; nothing),
    lb=0, ub=0, label=:pass,
)
time_dependence!(pre; autonomous=true)
ocp = build(pre)
```

Getters, editing and the round trip need nothing more:

```@example dev
blk = constraint_block(ocp, :interior)
blk.times, dimension(blk), build(PreModel(ocp)) == ocp
```

```@example dev
ocp2 = update_constraint(ocp, :pass; time="τ")
constraint_block(ocp2, :interior).times
```

Writing this example showed three gaps of the interfaces, filled before it: the setter
`time_point!` (and the getters `time_point`, `time_points`), `declaration_keywords`, and
the public helper `check_bounds`.

**Checking the callbacks.** `TestKit.check_conventions(ocp)` calls every callback of a
model once at a sample point. It visits every cost term and every constraint block
through three hooks of `OptimalControlModels.TestKit`: `block_callbacks(block)`, the
callbacks of a block as `(what, f!, rows, shape)`; `term_callback(term)`, the callback of
a cost term and its shape; and `sample_arguments(shape, ocp)`, the arguments of a
callback of that shape. A block, a term or a shape without a method is reported as not
checked, never skipped silently. The interior-point kind adds two methods
(`test/extensions/InteriorPointTestKit.jl`):

```julia
function TestKit.block_callbacks(b::InteriorBlock)
    labels = sort!(collect(keys(b.rows)); by=l -> first(b.rows[l]))
    return [
        ("interior constraint :$l", b.functions[l], length(b.rows[l]),
         InteriorShape())
        for l in labels
    ]
end

function TestKit.sample_arguments(::InteriorShape, ocp::Model)
    x0, xf, v, e... = TestKit.sample_arguments(EndpointShape(), ocp)
    return (xf, v, e...)
end
```

The test problems are `TestKit.problems()` and, for the quantum models,
`Quantum.QuantumTestKit.problems()`. `TestKit.check_problem` checks both.

## Adding a cost term

A cost term is a subtype of `OptimalControlModels.Objective.AbstractObjectiveTerm`. The
objective holds a tuple of terms, and `find_term(objective, T)` finds a term of type `T`
in a type-stable way. A cost at an interior time point, for instance, is a struct holding
the name of the time point and a function `φ(xτ, v)`; a consumer reads it with
`find_term(objective(ocp), InteriorCost)`. The setter `objective!` takes `mayer` and
`lagrange`; terms of an extension are given as objects, with
`objective!(pre, criterion, terms...)`, and read back with `objective(pre)`. In the same
way, a dynamics form of an extension is declared with `dynamics!(pre, d)` and read with
`dynamics_declaration(pre)`. A term holding a callback adds the
TestKit hook `term_callback(term)`. The fields of `PreModel` are internal: an extension reads a
pre-model with its getters (`times(pre)`, `state(pre)`, `constraint(pre, label)`, …)
and writes it with the setters.

## Adding an argument kind: the parameter λ

The parameter is designed but not implemented in v0.1 ([specification](@ref not-in-v01)).
An argument kind is a subtype of `OptimalControlModels.Arguments.AbstractArgument`
(`name`, `components`, `dimension`, and `==`, `hash`). Extension arguments are declared
with `argument!(pre, key, a)`, which runs the checks of the setters, and removed with
`remove_argument!`; they come after `v` in every callback, in order of declaration, only
when declared, so models without them are unaffected. A model holds them in a
`NamedTuple` (`extension_arguments(ocp)`, `argument(ocp, key)`), so `arguments(ocp)` is
type-stable; `TestKit.check_conventions` passes one sample per extension argument
(a scalar or a vector, from its dimension). The steps are: the argument type, with `parameter_dependence(::Parameter) =
WithParameter()` (the trait of the model follows) and `is_time_dependent` left to its
default `false` (the display writes `λ`, not `λ(t)`); its setter `parameter!`, a call
to `argument!`, after which callbacks take `(t, x, u, v, λ)` and `(x0, xf, v, λ)`; and
`fix_parameter(ocp, λ̄)`, which returns the same problem with the callbacks closed over
``\bar\lambda``.

## How the abstract syntax works

The macros `@def`, `@update` and `@update!` share four stages. None of them uses `eval`,
and only the setters change the problem. The modules of the stages are internal: they are
described here for who reads the code, and can change in any release.

1. **Syntax**, when the macro is expanded (`OptimalControlModels.Syntax`). Each line becomes
   a `Statement`, plain data, after the aliases are replaced. In a formula, each place where
   a name may be one of the problem is a *site*, and the formula becomes a closure that
   receives the meaning of its sites. At this stage, nothing is known of the names: those of
   an update are in a model that exists only at run time.
2. **Resolution**, at run time (`OptimalControlModels.Resolution`). A `NameTable` is made
   from the pre-model. `resolve` gives each site a selector (the state now, a component of
   the final state, the variable, a name of the user, …), and the set of selectors gives the
   kind of a constraint and the dependence on time.
3. **Application** (`OptimalControlModels.Abstract`). `apply_statement!(Val(role), pre, s,
   tab)` calls the setter. The removals come first, then the declarations, then the rest.
   The errors are collected and thrown together. `@update!` works on a copy, so that an
   error changes nothing.
4. **Records** (`OptimalControlModels.Definitions`). The pre-model keeps a `StatementRecord`
   for each statement, with the meaning of its names.

The selectors are types, hence the functions of a model are type-stable, and a vector
literal does not allocate. A function made from a statement also says whether it reads the
time, and for which dimensions it was written: `build` infers the time dependence from the
functions, and refuses those whose arguments have changed. This stays with the functions
through every edit.

**Definitions.** The definition of a problem is a subtype of
`OptimalControlModels.AbstractDefinition`. One that depends on the content of the problem
adds a method to `OptimalControlModels.current_definition(d, pre)`, which returns what still
holds of `d`; `build` and the getters call it. The setters thus know nothing of the
definitions.
