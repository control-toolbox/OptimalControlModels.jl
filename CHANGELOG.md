# Changelog

All notable changes to OptimalControlModels will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.0.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

## [0.4.0] - 2026-12-19

### 💥 Breaking Changes

- **One multiplier per row of the constraints in a `Solution`** ([#114](https://github.com/control-toolbox/OptimalControlModels.jl/pull/114)), instead of the three parts `lower`, `upper` and `equality`. A row with one finite bound has a non-negative multiplier, as before. A row with two finite bounds has one signed multiplier, positive when the upper bound is active and negative when the lower one is, as the Lagrange multipliers of most solvers of nonlinear programming (ct-conventions, `SGN3`).
- **The multiplier of an equality changes sign**, so that an equality is a row with two equal bounds.
- See [BREAKING.md](BREAKING.md) for the code to change.

### ✨ New Features

- **`0` for the multipliers of a kind that are all zero**: `multipliers=(path=0,)`, for any number of rows. It replaces `(path=(;),)`.

### 📚 Documentation

- **Download counters**: the README shows the monthly and the total downloads, as that of OptimalControl.jl.
- **Dependencies**: the README says that the package depends on CTBase.jl, as it does since 0.3.0.
- **README kept up to date by a workflow**: `README.md` is generated from `README.template.md` and from the texts shared by the packages of control-toolbox, as for OptimalControl.jl (`UpdateReadme.yml`, every Monday). Edit the template, not `README.md`.
- **Contributing**: `CONTRIBUTING.md` is now the text shared by the packages; how to propose a domain submodule is in the developer guide.

### 🧪 Testing

- **The check with `juliac --trim=safe` is the shared workflow `trim.yml` of CTActions** ([#107](https://github.com/control-toolbox/OptimalControlModels.jl/pull/107)): the workflow `Trim` replaces the job of the same name, compiles the same program, and now also compares its output with that of `julia`.

### ✅ Compatibility

- **Breaking changes** for the code that builds a `Solution` with multipliers, or reads them. Nothing changes for a problem or a model.

## [0.3.2] - 2026-12-14

### 🐛 Bug Fixes

- **Other places that `juliac --trim=safe` refused now compile**, with the same results and the same errors: `computed_violation(sol, label)`, for a label known at run time too; `computed_violation(sol)` for a solution without a grid, and for a quantum model with constraints of kind `:point`; `with_times` for a quantum model with constraints of kind `:point`, which is no longer built again.

### 📚 Documentation

- **Compiled programs**: the page lists other functions that are dynamic (`==` and `hash` of a model, `expression`, `dynamics_parts`, `PreModel(ocp)`), and says that `@warn` and `@info` print nothing in a compiled program.

### 🔄 Refactoring

- **Domain interface**: two hooks, `Editing.time_issues(block, times)`, what the constraints of a block say of other times, and `Solutions.label_parts(block)`, the functions of a block that has one for each constraint; and a helper, `Times.on_point(f, times, name)`. The defaults keep the former behaviour, and a domain has nothing to change.

### ✅ Compatibility

- **No breaking changes**: see the note in [BREAKING.md](BREAKING.md).

## [0.3.1] - 2026-12-14

### ✨ New Features

- **The type of a solution is known to the compiler**: `Solution(ocp; …)`, with the same arguments and the same checks, compiles with `juliac --trim=safe`, and code that uses its result is type-stable. This holds for the models and the quantum models. When a function given to it throws an exception that is not one of OptimalControlModels or CTBase, the issue says what is wrong in a shorter text than that of Julia.
- **Trajectories with the size of their values in the type**: `SampledTrajectory{(2,)}(grid, values)`, `ConstantTrajectory{(2,)}(value)` and `SelectedTrajectory{()}(X, rows)`, for which the compiler knows the type of the result.
- **The same problem with other numbers, without building it again**: `with_bounds(ocp, label; lb, ub)` and `with_times(ocp; t0, tf)` give a new model of the same type, known to the compiler, and compile with `juliac --trim=safe`.
- **`map_functions(w, ocp)` no longer reopens the model** when its dynamics, costs and constraints are those of the package: same result, with a type known to the compiler, and it compiles with `juliac --trim=safe`.
- **Display of a trajectory on one line**: `SampledTrajectory(2 values, 101 nodes on [0.0, 1.0])`.

### ⚡ Performance

- **Extension of a local operator to all the sites of a quantum model**: about ten times faster on eight sites of dimension 2, with the same result. `hamiltonian_matrix` uses it, as does `build` for a model with local terms.

### 🐛 Bug Fixes

- **Other places that `juliac --trim=safe` refused now compile**: `computed_violation(sol; grid)`, `hamiltonian_matrix`, the functions of the constraints of kind `:point` for a constant label, `multipliers` for a kind that the model does not have, and `string(ocp)`.
- **Errors on the kinds of constraints**: that of an unknown kind names the kinds of OptimalControlModels, and says that an extension can add others, instead of listing the methods loaded. `multipliers(sol, kind)` says that the model has no constraint of this kind.
- **Dynamics and constraints of `@def` take any type of scalar**, as the costs do: a value that is not a number, an array nor a tuple is a collection if it has a length, and a scalar if not. A type of number that is not a subtype of `Number` can then be given to the functions of a problem.
- **Four places that `juliac --trim=safe` refused now compile**, with the same results and the same messages: `constraint_rows(ocp, label)` and `constraint_bounds(ocp, label)`, whose results have a type known to the compiler; `gate_infidelity`, which no compiled program could call; the error of a part of a problem declared twice; the error of `SelectedTrajectory` for rows that are not components of the trajectory (an empty selection is now written `[]` in it, instead of `Int64[]`).

### 📚 Documentation

- **Place in control-toolbox**: the README presents OptimalControlModels.jl next to OptimalControl.jl and OptimalControlProblems.jl, at the same level.
- **A page on compiled programs**: what can be used in a program compiled with `juliac --trim=safe`, what is dynamic, and the static way to do the same thing. The program `test/trim/consumer.jl` is compiled and run by the job "Trim" of the continuous integration.

### 🔄 Refactoring

- **Domain interface**: two hooks, `Editing.has_plain_bounds(kind)` and `Editing.has_plain_fields(ocp)`, by which a domain says that `with_bounds` and `with_times` may change its constraints and its models without building them again. A third one, `Solutions.has_plain_arguments(shape)`, says that the constraints of a kind can be evaluated together. Their default is `false`, and a domain has nothing to change.
- **The size of the state of a quantum model is the last type parameter of `QuantumState`** (developer API): `QuantumState{:propagator,(4, 4)}`. Signatures and tests as `QuantumState{:propagator}`, and the constructor `QuantumState{S}(name, dims, columns, entries)`, are unchanged.
- **The functions of a `PointBlock` are in a `NamedTuple`**, instead of a `Dict`, and their types and the number of rows are in the type of the block (developer API). `block_function(block, label)` is unchanged.
- **The number of rows is the last type parameter of `BoxBlock` and `NonlinearBlock`** (developer API). Signatures and tests with the former parameters, as `BoxBlock{K,T}`, and the constructors without parameters are unchanged; only a constructor call that writes all the parameters has to add it.

### ✅ Compatibility

- CTBase 0.30.22 or later in the series 0.30: its errors can be displayed in a compiled program, with Julia 1.13.

## [0.3.0] - 2026-12-14

### 💥 Breaking Changes

- **The exceptions and the traits are those of [CTBase.jl](https://github.com/control-toolbox/CTBase.jl)**, the only control-toolbox package that OptimalControlModels depends on. The field `reason` of the exceptions and of `Issue` is now `msg`, an optional field that is not given is `nothing` instead of `""`, and `OCMException` is replaced by `CTException`. `time_dependence(ocp)`, `control_dependence(ocp)`, `variable_dependence(ocp)` and `parameter_dependence(ocp)` return a type, `Autonomous`, instead of a value, `Autonomous()`. See [BREAKING.md](BREAKING.md) with the code to change.
- **An array of the wrong size given to a function of a quantum model** (the dynamics, the vector of the coefficients, a functional) is reported by a `DimensionMismatch` instead of an `IncorrectArgument`, as in the functions made by `@def`: the message is built only when it is displayed. See [BREAKING.md](BREAKING.md).

### 🔄 Refactoring

- **One owner for each name**: `IncorrectArgument`, `PreconditionError`, `NotImplemented`, `ParsingError`, `Issue`, `TimeDependence`, `Autonomous`, `is_autonomous`, `has_control` and the others are the objects of `CTBase.Exceptions` and `CTBase.Traits`, exported again, so that they do not clash with those of another package that uses CTBase. `InconsistentModel`, `InconsistentSolution` and the parameter dependence stay in OptimalControlModels.
- **Display of the errors**: those of CTBase, except for `InconsistentModel` and `InconsistentSolution`, whose display is unchanged.

### ✅ Compatibility

- Julia 1.10 or later. A new dependency: CTBase 0.30.20 or later in the series 0.30.
- A package that has `OptimalControlModels = "0.2"` in its `[compat]` adds `0.3`, after the changes of [BREAKING.md](BREAKING.md) that concern it.

## [0.2.0] - 2026-12-13

### 💥 Breaking Changes

- **Inputs that 0.1.0 accepted with another meaning than intended, or with an error when the functions were called, are refused** by `@def`, `@update` and `build`. They are in the bug fixes below, and in [BREAKING.md](BREAKING.md) with the code to change.
- **`definition!` is developer API**: public and no longer exported, it takes an `AbstractDefinition` only. `definition!(pre, ::Expr)` and `ExpressionDefinition` are removed: `@def` keeps the statements of a problem, and another parser brings its own type of definition (developer guide, "Definitions"). The test problem `nonautonomous` of `TestKit` has no definition any more. See [BREAKING.md](BREAKING.md).

### ✨ New Features

- **Solutions of quantum models**: the state and the costate of a `Solution` of a `quModel` are complex arrays of the size of the state, a vector or a matrix, given as functions, trajectories or pairs `(grid, values)` with the nodes along the last dimension. The conventions hold with the real inner product, `H = p⁰ f⁰ + Re tr(p* f) + …` (spec, "Complex state"). Real values given for the state or the costate are converted to complex. `computed_violation` computes the kinds `:input`, `:static` and `:point`; `TestKit.check_solution` checks quantum models; `QuantumTestKit` has the problem `spin_flip` and its exact solution (`exact_solutions`, `exact_solution`).
- **Trajectories whose values are arrays**: the parameter `N` of `AbstractTrajectory{N}` is the size of the values, always a tuple: `()` for numbers, `(n,)` for vectors, `(n, k)` for matrices; on `K` times, the values have one more dimension, the last one, of length `K`. `FunctionTrajectory(f, size)`, and the keyword `size` of `SampledTrajectory`.
- **Domain interface**: four new hooks, `Basics.value_size`, `Solutions.arguments_along`, `Solutions.arguments_at_ends` and `TestKit.known_initial_state`, and a helper, `Resolution.scalar_value`.
- **Display of a solution** in `text/plain`: the status, the times, the trajectories (sampled or functions of the time), the variable, the objective, the costate and `p⁰`, the kinds with multipliers, and the report of the producer. Documentation page "Solutions".
- **Exact solutions and a checker in `TestKit`**: `exact_solutions()`, `exact_solution(name)` (the double integrator with energy and with time cost, and the new test problem `linear_max`, a maximisation with an active control box and scalar arguments), with their costate and multipliers; `check_solution(sol; grid, tol)` checks the necessary conditions of the maximum principle in the conventions of the spec by finite differences: the dynamics, the costate equation, the stationarity in the control, the transversality, the condition on each component of the variable (free times included), the signs and the complementarity of the multipliers, that `p⁰`, the costate and the multipliers are not all zero, and the constraints. The step in time follows the horizon, the errors are relative to the size of the terms, and what cannot be checked is reported as such (the conditions that need multipliers that were not given, for instance).
- **Computed violation of the constraints**: `computed_violation(sol, label; grid)` (on the grid of the state by default for a constraint of path shape) and `computed_violation(sol; grid)` (the largest over the constraints that can be computed), from `constraint_function` and the bounds; `constraints_violation(sol)` is the value reported by the producer.
- **Multipliers of the constraints in a solution**: `Solution(ocp; multipliers = (path = (lower = …, upper = …), boundary = (equality = …), …))`, keyed by kind, with for each kind the fields `lower` (``\mu^-``), `upper` (``\mu^+``) and `equality` (``\lambda``), one row per row of the block, zero where not given; functions of the time for a kind of path shape, vectors for a kind of endpoint shape. Checked against the model (kinds, fields, shapes, zeros on the rows where a part does not apply). Getters `has_multipliers`, `multipliers(sol, kind)` and `multiplier(sol, label)`. The kind interface has `multiplier_shape(kind)` (default: `signature(kind)` for a nonlinear kind), and the trajectories have `SelectedTrajectory`, for the rows of one constraint. The conventions are those of the maximum principle in its maximisation form (spec, "Multipliers").
- **Solutions** (`OptimalControlModels.Solutions`): `Solution`, a subtype of `AbstractSolution`, built by `Solution(ocp; state, control, variable, costate, objective, successful, status, message, iterations, constraints_violation, costate_normalisation, infos)` and checked against the model, every problem reported at once in the new exception `InconsistentSolution`. Trajectories are given as trajectories, functions of the time or pairs `(grid, values)`, put on the domain `[t0, tf]` of the solution (free times read from the variable) and evaluated once to check their shape. Getters: `model`, `state`, `control`, `variable`, `costate`, `costate_normalisation` (``p^0``, of the sign of the criterion in the normal case), `initial_time`, `final_time`, `time_grid`, `objective`, `iterations`, `status`, `message`, `successful`, `infos`, `constraints_violation`, and the dimension and name getters of the model; they apply to any subtype of `AbstractSolution` with the fields of a `Solution`, or with its own methods. The multipliers of the constraints come next.
- **Trajectories** (`OptimalControlModels.Trajectories`, developer API, public): functions of the time with the values of one argument, for the solutions to come. `FunctionTrajectory`, `ConstantTrajectory` and `SampledTrajectory` (with `Linear` or `PiecewiseConstant` interpolation, and no other), all subtypes of `AbstractTrajectory{N}`; evaluated at a time (a number in dimension 1), on a vector of times (a vector in dimension 1, an `N × K` matrix otherwise) or in place; a `DomainError` outside their domain, up to a few units of rounding at its ends. Getters `time_grid` (exported), `interpolation`, `domain`, `with_domain`, and `values` of a sampled trajectory (`nothing` for another).

### 🐛 Bug Fixes

- **A cost that reads nothing of the problem is refused** by `@def` and `@update` (`tf → min` with `tf` not declared), with the two ways to write what was meant.
- **A relation as a side of a constraint is refused** by `@def` and `@update` (`(0 ≤ x₁(t)) ≤ 1`). The display puts parentheses around a formula that binds less than `≤`.
- **`update_hamiltonian_term!` takes `sites`**, the order in which the new matrix is given, required for a term on several sites.
- **A cost that is a vector is refused** by `@def` and `@update`, when the block is run if the expression shows its length, otherwise by a `DimensionMismatch` when the function is called.
- **The names of values of Julia** (`Inf`, `NaN`, `nothing`, `missing`, `true`, `false`) are refused by `@def` and `@update` as names of arguments, components and labels.
- **Quantum constraints without argument**: `build` reports a `:static` constraint without variable, and an `:input` constraint without control nor variable.
- **The label of a local operator** with several parts (`:zz` for `:zz_1`, `:zz_2`) is accepted by `hamiltonian_term` (a vector of terms), `update_hamiltonian_term!` (the coefficient, not the matrix) and `remove_hamiltonian_term!`, and no other term can take it.
- **Components of a trajectory** (`SelectedTrajectory`, as `multiplier(sol, label)` gives them): `time_grid` and `interpolation` are those of the trajectory they come from, and the evaluation in place allocates nothing when it is sampled or constant.
- **The getters of the kind `:state` of a quantum model agree**: `state_constraints_box` is an empty block and `dim_state_constraints_box` is 0, as `constraint_block(qu, :state)` and `dim_constraints(qu, :state)`, instead of a `PreconditionError`.
- **`quantum_state!` accepts the shape `:states`**, which `state_shape` returns, with the number of states in the new keyword `count`.
- **A grid outside `[t0, tf]`** given to `computed_violation` or `TestKit.check_solution` is an `IncorrectArgument` with the points, instead of a `DomainError`, and so is a tolerance that is not a positive number (`tol=NaN` accepted everything).
- **Labels and kinds given as strings** are accepted by `multipliers`, `has_multipliers`, `multiplier` and `computed_violation`, and `multipliers` says when it is given a label, or a symbol that is not a kind.
- **A coefficient of a Hamiltonian with an inner product**, as `2 * u(t)' * u(t) * X₁`, is evaluated without allocation.
- **The display of a quantum pre-model** shows the name of the state in the `:point` constraints. The display hook `declaration_text` has an optional method with the names, `declaration_text(d, names)`.
- **Errors of wrong length in the functions made by `@def`**: the message is a `LazyString`, with the same text and the same exception (`DimensionMismatch`). The functions in place (dynamics, constraints) build no string.
- **The coefficients that `@def` makes for the terms of a Hamiltonian are plain data** (`isbits`) when what they capture is: the text shown by the display is now in the term (`HamiltonianTerm`), no longer in the coefficient. When the value of a coefficient is not real, the message quotes its factors that are formulas.

### 🧪 Testing

- The functions made by `@def` are tested to be plain data (`isbits`), and analysed by JET.
- The minimal domain (`test/domains/MatrixDomain.jl`) has `dynamics_parts`, and is checked by `TestKit.check_conventions`. The guard of the domain interface refuses an internal module under another name (an assignment, `getfield`).

### 📚 Documentation

- `TestKit.check_solution` says what it does not see: the objective reported is not compared with the cost, and a jump of the costate between two points of the grid is missed.
- The getters of a solution return what it stores, which is not to be changed (`variable`, the multipliers of endpoint shape, `infos`, `time_grid`).
- **A logo**, on the site and in the README. It is derived from the Julia logo (© Stefan Karpinski) and is under the same licence, CC BY-NC-SA 4.0; the package stays under MIT.
- **Home page**: a card for quantum control and one for solutions, and every card leads to its page. The credit and the licence of the logo are on a page of their own, "Logo", under "About" in the menu.

### ✅ Compatibility

- Julia 1.10 or later, and no change in the dependencies.
- A package that has `OptimalControlModels = "0.1"` in its `[compat]` adds `0.2`, after the changes of [BREAKING.md](BREAKING.md) that concern it.

## [0.1.0] - 2026-12-10

### ✨ New Features

- **First stable version.** It holds everything of the betas 0.0.1-beta to 0.0.4-beta below, the quantum models of `OptimalControlModels.Quantum` included (they are in v0.1.0, contrary to the note of 0.0.4-beta), and the changes listed here, which were released as 0.0.5-beta.
- **`NotImplemented`**, a new subtype of `OCMException` with the field `required_method`: thrown by the fallbacks of the extension interfaces (dynamics forms, objective terms, constraint kinds and declarations) when a method is missing, in place of an `IncorrectArgument`.
- **`IncorrectArgument` has the fields `got` and `expected`** (keywords, empty by default), shown by `showerror` when set, and filled where the value received is known.
- **`OptimalControlModels.DOMAIN_INTERFACE`** lists the internal names of the core that a domain submodule (`src/<Domain>/`, such as `Quantum`) may use: 76 hooks, to which a domain adds methods, and 98 helpers, which it calls. It is not public: it may change in any release, and every change is recorded here and in [BREAKING.md](BREAKING.md).

### 🛠 Enhancements

- **Every `IncorrectArgument` and `PreconditionError` has a suggestion.**
- **The functions of an autonomous problem are shown without the time**: `f(x(t), u(t))`, `∫ f⁰(x(t), u(t)) dt`, and, for a quantum model, `c(u(t), v)`. `DisplayNames` has the field `autonomous`, read with `is_autonomous(names)`; its constructor without it is kept and shows the time. A model type without `time_dependence` is shown with the time. A block shown on its own, out of its model, keeps the time.

### 🔄 Refactoring

- **62 names of the core lose their `_`**, since they are part of the domain interface (list in BREAKING.md); `Quantum` lists what it takes from the internal modules `Syntax` and `Resolution`, so that the guard test reads it (a standing deviation of MOD5, in `AGENTS.md`).
- `QuantumSyntax` no longer exports `expression`, which `Definitions` also has; the docstring of `quModel` says why its prefix is lowercase.

### 🧪 Testing

- **A guard test** checks that the domain submodules use only the public API and the domain interface.
- **Reproducible draws**: the random matrices of the quantum tests come from seeded generators, set again at the start of each testset.
- **Testsets named by what they check**; the review they come from is in a comment.
- **`@inferred` with the allocation checks** of the functions of the test problems, and **`JET.@test_opt`** in `test/jet.jl` on their dynamics, path constraints and costs.
- **One `allocs` and one `reasons`**, in `runtests.jl`.
- **A coefficient with twelve factors** checks that the product of the factors of a quantum coefficient stays inferred and allocation-free.

### 📚 Documentation

- **Agent and contributor files**: `AGENTS.md` (ct-conventions v0.15.0 and ct-agents v0.5.0 pinned, read from git-ignored clones), `CONTRIBUTING.md` (including how to propose a domain submodule), `.markdownlint.json` and `_typos.toml`; `CLAUDE.md` reads `AGENTS.md`.
- **Documentation pages**: the specification states its design decisions on its own terms; every table column states its alignment (`SITE19`); code lines stay within 75 characters (`SITE9`).
- **The error table of the specification** lists `NotImplemented` and the `DimensionMismatch` of the functions made from statements.
- **A minimal domain submodule**, `test/domains/MatrixDomain.jl` (a real square-matrix state), written outside the package with the public API and the domain interface, tested, and shown in the new chapter "Adding a domain submodule" of the developer guide; `CONTRIBUTING.md` says how to propose a domain from a fork.
- **Installation from the General registry**: the README, the home page and the getting-started page install the package with `Pkg.add("OptimalControlModels")`; the README links the stable documentation.

### ✅ Compatibility

- **No breaking change for a stable version**: these change the behaviour of the betas v0.0.x only (`NotImplemented` in the fallbacks, the fields of `IncorrectArgument`, the display of autonomous problems, the renamed internal names of the domain interface). See [BREAKING.md](BREAKING.md).

## [0.0.4-beta] - 2026-12-08

### ✨ New Features

**Quantum models**, in the submodule `OptimalControlModels.Quantum`. They are not in v0.1.0, and are planned for the next version.

- **Problems covered**: a complex state on a product of sites, which follows the Schrödinger equation with a Hamiltonian given by its local terms; infidelities of a gate and of a transfer, expectation of an operator, integral cost on the control; constraints of kinds `:input`, `:static` and `:point`, with strict targets.
- **The same ways to write a problem**: the functional API, `@def`, `@update` and `@update!` give a `quModel`, whose getters keep the sites and the terms.
- **Test problems** in `Quantum.QuantumTestKit`.

Also new:

- **`a = b, replace` and `a = b, remove` are errors** in `@def` and `@update` (#46).

### ✅ Compatibility

- **No breaking changes**: beta. See [BREAKING.md](BREAKING.md).

## [0.0.3-beta] - 2026-12-07

### ✨ New Features

- **Abstract syntax**: `@def begin … end` writes a problem as on paper (`ẋ(t) == [v(t), u(t)]`, `∫(u(t)^2) → min`) and gives the same model as the functional API. All the errors of a block are reported at once, in a `ParsingError`, with their lines. `@update ocp` and `@update! pre` add, replace or remove statements, in a new model or in a pre-model. The model keeps its statements (`expression(ocp)`) and shows their formulas. (#44)
- **Comparison with CTParser**, with the reason of each difference, in `legacy.md`, §9.

### ✅ Compatibility

- **No breaking changes**: beta. See [BREAKING.md](BREAKING.md).

## [0.0.2-beta] - 2026-12-06

### ✨ New Features

- **Transformation of all the callbacks of a problem at once**: `map_functions` (#21).
- **`TestKit.check_conventions`** checks the callbacks of extensions too, and reports what it cannot check (#22).
- **`unsupported_members` and `check_supported`**: a package that reads a model can refuse what it does not handle (#24).
- **Constraints by label** (`constraint_rows`, `constraint_bounds`, `constraint_function`, `has_default_label`), `expression`, dimensions of a pre-model, criteria `:MIN` and `:MAX` (#29).
- **One-line display of the parts of a problem**; the length of the variable is checked when a free time is read (#30).

### 🐛 Bug Fixes

- **An edit that merges boxes on a new component gives its warning** (#28).

### 📚 Documentation

- **Comparison with CTModels**, with the reason of each difference, in `legacy.md` (#26, #29, #30).

### ✅ Compatibility

- **No breaking changes**: beta. See [BREAKING.md](BREAKING.md).

## [0.0.1-beta] - 2026-12-06

### ✨ New Features

First release: the description of optimal control problems through a functional API.

- **Writing a problem**: a `PreModel`, its setters (`time!`, `state!`, `control!`, `variable!`, `dynamics!`, `objective!`, `constraint!`, `time_dependence!`, `definition!`), then `build`, which reports all the inconsistencies at once; `validate` lists them without building.
- **Problems covered**: fixed or free initial and final times, with or without control and variable, dynamics given at once or by pieces on any sets of rows, Mayer, Lagrange and Bolza costs, box constraints on the state, the control and the variable, nonlinear path and boundary constraints.
- **Reading a model**: getters for every part of a problem, traits and predicates, and `check_supported`, with which a package refuses the models it does not handle.
- **Editing a model**: `PreModel(ocp)` reopens it; `rebuild`, `add_constraint`, `update_constraint` and `remove_constraint` return a new one; `map_functions` transforms all its functions.
- **Display** of pre-models and models in mathematical form.
- **Extensions by new types and methods**: arguments, constraint kinds, cost terms, dynamics forms. `TestKit` checks them.

### ✅ Compatibility

- **No breaking changes**: first release. See [BREAKING.md](BREAKING.md).
