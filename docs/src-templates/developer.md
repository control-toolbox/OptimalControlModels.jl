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
6. `multiplier_shape`, the shape of its multipliers in a solution: `EndpointShape()`
   here (vectors, as for the boundary constraints), since its callbacks have a shape of
   their own. Without it, a solution that gives these multipliers is reported as
   inconsistent; the violation of the kind is not computed by
   `computed_violation(sol; grid)`, which leaves it out.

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

Some test problems have an exact solution, with its costate and multipliers:
`TestKit.exact_solutions()` gives their names and `TestKit.exact_solution(name)` the
`Solution`. `TestKit.check_solution(sol; grid)` checks a solution against the necessary
conditions in the conventions of the specification (dynamics, costate equation,
stationarity in the control, signs and complementarity of the multipliers,
transversality, constraints), by central differences on `grid`: a producer of solutions
can test its own on these problems.

## Adding a trajectory type

A solution holds its trajectories as subtypes of
`OptimalControlModels.Trajectories.AbstractTrajectory{N}`, where `N` is the size of the
values, always a tuple: `AbstractTrajectory{()}` for numbers, `AbstractTrajectory{(2,)}` for
vectors of length 2, `AbstractTrajectory{(4, 2)}` for matrices. A producer whose trajectories have their own
representation (a polynomial on each interval of a mesh, for instance) gives them as
they are, with a type of its own and these methods:

1. `Trajectories.value_at(X, t)`, the value at a time `t` of the domain (the domain is
   checked before, with its tolerance), and optionally, for values that are arrays,
   `Trajectories.value_at!(out, X, t)`, in place without allocation (by default, from
   `value_at`);
2. `Trajectories.domain(X)`, the interval `(a, b)` where it is defined (by default the
   field `domain`), and `Trajectories.with_domain(X, (t0, tf))`, a copy on
   ``[t_0, t_f]``, called by `Solution`; it throws an `IncorrectArgument`, whose
   message is reported, for a domain that its data do not cover (another exception is
   reported with its message);
3. optionally `Trajectories.time_grid(X)`, its grid (by default `nothing`), used as the
   default grid of `computed_violation` and of `TestKit.check_solution`.

The evaluations `X(t)`, `X(ts)` and `X(out, ts)` are generic. A method that is missing is
reported by a `NotImplemented` that names it. This is also the way to have another
interpolation than those of `SampledTrajectory`, which takes `Linear()` and
`PiecewiseConstant()` only.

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
WithParameter` (the type, without parentheses) (the trait of the model follows) and `is_time_dependent` left to its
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
`OptimalControlModels.AbstractDefinition`. A parser other than `@def` defines its own, and
stores it with `OptimalControlModels.definition!(pre, d)`, which is public and not exported:

```julia
struct MyDefinition <: OptimalControlModels.AbstractDefinition
    expr::Expr
end
# it holds a mutable object, hence these three methods
Base.copy(d::MyDefinition) = MyDefinition(deepcopy(d.expr))
Base.:(==)(a::MyDefinition, b::MyDefinition) = a.expr == b.expr
Base.hash(d::MyDefinition, h::UInt) = hash(d.expr, hash(:MyDefinition, h))
# optional: what `expression(ocp)` gives
OptimalControlModels.expression(d::MyDefinition) = deepcopy(d.expr)

OptimalControlModels.definition!(pre, MyDefinition(ex))
```

The display shows the name of the type, or the text given by a method of
`OptimalControlModels.definition_text`. A definition that depends on the content of the problem
adds a method to `OptimalControlModels.current_definition(d, pre)`, which returns what still
holds of `d`; `build` and the getters call it. The setters thus know nothing of the
definitions.

## Adding a domain submodule

A *domain submodule* adds a new kind of problem, with its own state, model type and
statements of `@def`: `OptimalControlModels.Quantum` is one, for closed quantum systems.
Unlike the extensions above, it lives in the package, in `src/<Domain>/`, and is proposed
from a fork of the repository (see [Proposing a domain submodule](@ref)).

A domain uses the public API and the **domain interface**, the internal names of the core
listed in `OptimalControlModels.DOMAIN_INTERFACE`: *hooks*, functions to which a domain adds
methods, and *helpers*, which it calls. The domain interface is not public: it may change
in any release, and every change is recorded in `CHANGELOG.md` and `BREAKING.md` with the
code to change, so that the maintainer of a fork can follow. The domain submodules of the
repository change in the same pull request. A test (`test/test_meta.jl`) checks that every
internal name used in `src/<Domain>/` and in `test/domains/` is in the domain interface: a
new submodule is checked as soon as its pull request is opened. It also refuses an internal module
under another name, as `const R = OptimalControlModels.Resolution`, which would hide the names used.

The pieces of a domain, with Quantum as the worked example:

1. **The state**, a subtype of `AbstractArgument` with `dimension`, `components` and
   `argument_names` (`QuantumState` in `src/Quantum/Schrodinger.jl`, complex:
   `Arguments.is_complex`), and its setter (`quantum_state!` in
   `src/Quantum/QuantumSetters.jl`), which uses the checks `check_once`, `check_name` and
   `check_new_names` of `PreModels`.
2. **The model type**, a subtype of `AbstractModel` with the fields of a `Model`, made by
   `build` through a method of `Models.freeze` on the type of the state, with the traits and
   `dynamics_parts` (the pieces of the dynamics, read by the test kit), and
   `Models.own_parts` (the parts of the pre-model that the model keeps, so that
   `build(PreModel(ocp)) == ocp`) and, if needed, `Models.compared_parts` (`quModel` in
   `src/Quantum/QuantumModels.jl`).
3. **The statements of `@def`.** At expansion, `Syntax.read_space` (a set, as `C²`),
   `Syntax.read_role` (a word after an expression) and `Syntax.read_equation` give a `Draft`
   of the statement (`src/Quantum/QuantumSyntax.jl`); at run time,
   `Abstract.apply_statement!(Val(role), pre, s, tab)` calls the setter, reading the values
   with `resolve` and `constant` of `Resolution` (`src/Quantum/QuantumAbstract.jl`, and
   `src/Quantum/QuantumResolution.jl` for the formulas of the domain).
4. **The display**: `Display.title` and `Display.state_lines`, and the other hooks of
   `Display` (`src/Quantum/QuantumDisplay.jl`).
5. **The test kit**: `TestKit.sample_arguments`, `TestKit.check_dynamics!` and the test
   problems of the domain (`src/Quantum/QuantumTestKit.jl`).
6. **The solutions**: `Basics.value_size`, the size of a value of the state, when it is not
   a vector of length `dimension` (`src/Quantum/Schrodinger.jl`). It sets what the
   callbacks receive from a solution: the violation of the constraints and
   `TestKit.check_solution` call the dynamics, the costs and the constraints with the value
   of the trajectory, of this size. A domain whose callbacks take `vec(X)`, as the minimal
   domain below, does not add the method, and its solutions hold `vec(X)`; a domain that
   adds it writes callbacks that take the array. For callbacks of a new
   shape, `Solutions.arguments_along` (called at each time) or `Solutions.arguments_at_ends`
   (called once), from which the violation of the constraints is computed and the solution
   checked (`src/Quantum/QuantumSolutions.jl`), and `Solutions.label_parts` for a block with one
   function for each constraint; `TestKit.known_initial_state` when the
   initial value is a datum of the problem.
7. **The precompilation workload** of the domain (`src/Quantum/QuantumWorkload.jl`).

A minimal domain, problems whose state is a real square matrix, is in
`test/domains/MatrixDomain.jl`, written outside the package with the public API and the
domain interface only, and tested with the rest. Copy it to start a domain:

```julia
<!-- MATRIX_DOMAIN_CODE -->
```

### Proposing a domain submodule

Proposals are welcome, from a fork of the repository:

1. Open an issue first, describing the problems covered, the state and the syntax.
2. Start from the minimal domain above, `test/domains/MatrixDomain.jl`.
3. Open a pull request from your fork, with the submodule in `src/<Domain>/`, its tests and
   its documentation page. The submodule uses the public API and the domain interface only.
4. Expect a review of the scope (one kind of problem, nothing about solving), of the use of
   the domain interface (a new internal name it needs is discussed in the pull request, and
   added to the interface with a note in `CHANGELOG.md` and `BREAKING.md`), and of the tests
   and documentation.

### The domain interface

<!-- DOMAIN_INTERFACE_TABLE -->
