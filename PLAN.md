**OptimalControlModels.jl (OCM.jl) — design and implementation plan**

OptimalControlModels.jl (OCM) is an independent Julia package, in the control-toolbox organisation, for *describing* optimal control problems through a functional API (`PreModel` → setters → `build` → model → getters). It stands on the same level as OptimalControl.jl and OptimalControlProblems.jl, and any optimal control solver or tool can use it.

**Strong rules.**

1. **Independent.** OCM depends on no control-toolbox package (no CTBase or other CTX package). Everything it needs, traits included, it defines itself.
2. **Solver agnostic.** No type, field, keyword, docstring or test of OCM refers to a solving method, a solver, a discretisation, automatic differentiation or an optimisation modeller. The model holds the mathematics of the problem and nothing else.
3. **Extensible.** New arguments, constraint kinds, cost terms or dynamics forms are added as new types and methods, without editing existing code.

## 1. Reference feature set

The target is the functional API documented on control-toolbox.org (https://control-toolbox.org/OptimalControl.jl/dev/modelling/functional-api: `time!`, `state!`, `control!`, `variable!`, `dynamics!`, `objective!`, `constraint!`, `time_dependence!`, `build`), with every feature its current implementation offers. OCM is written from a clean design; the current implementation only serves as a checklist.

1. names and component names for time, state, control, variable, with uniqueness checks;
2. fixed or free initial and final times, a free time being a component of the variable (`ind0`, `indf`);
3. full dynamics `f!(dx, t, x, u, v)` and partial dynamics `dynamics!(pre, rg, f!)`, `dynamics!(pre, i, f!)`, whose pieces must tile `1:n`;
4. Mayer, Lagrange and Bolza costs, with `:min` or `:max`;
5. box constraints on state, control and variable (`rg`, `lb`, `ub`);
6. nonlinear path and boundary constraints (`f`, `lb`, `ub`, `codim_f`), equalities when `lb = ub`, unique labels;
7. autonomous or non-autonomous problems;
8. storage of an abstract definition (an expression) next to the model;
9. text display of the pre-model and of the model.

## 2. Design principles

1. **Mathematics only.** A model stores functions, dimensions, bounds, times, names and labels.
2. **Open families of types.** Arguments (t, x, u, v, later λ), dynamics forms, cost terms and constraint kinds are each an abstract type whose concrete subtypes are registered under a symbol. Core code never lists the members of a family.
3. **One argument layout.** A model holds the ordered list of its declared arguments; every callback signature is derived from it, so adding an argument kind changes signatures in one place.
4. **Editable pre-model, frozen model, lossless round trip.** `PreModel` is mutable and can be edited at any time; `Model` is immutable and type-stable; `build(PreModel(ocp))` gives back `ocp`.
5. **OCM leads.** OCM follows what is right for a description of problems, not the conventions of CTModels or CTParser, which will be updated and partly replaced by it; adaptations needed to integrate with OptimalControl.jl are made in that hierarchy, not in OCM (`dev-note.md`, 2026-12-06, "OCM leads").
6. **Own traits, on the model type.** OCM defines its traits and carries them as type parameters of `Model`, so predicates are resolved at compile time.

## 3. Data model

### 3.1 Arguments

| Argument | Setter | Dim | Value in callbacks when absent | Trait (defined in OCM) |
| --- | --- | --- | --- | --- |
| time t | `time!` | 1 | always present | `TimeDependence`: `Autonomous`, `NonAutonomous` |
| state x | `state!` | n | required | — |
| control u | `control!` (optional) | m | `nothing` | `ControlDependence`: `WithControl`, `ControlFree` |
| variable v (optimised) | `variable!` (optional) | q | `nothing` | `VariableDependence`: `WithVariable`, `NoVariable` |
| parameter λ (not optimised; future) | `parameter!` | r | slot absent | `ParameterDependence`: `WithParameter`, `NoParameter` |

Each argument is a subtype of `AbstractArgument`, with a name, component names and a dimension. Predicates come with the traits: `is_autonomous`, `is_nonautonomous`, `has_control`, `is_control_free`, `has_variable`, `has_parameter`. A dimension-1 argument is passed to callbacks as a scalar, while in-place buffers (`dx`, `val`) are always vectors; this convention is part of the specification.

**Callback signatures.** Two shapes cover every callback: *path* `(t, x, u, v)` for the dynamics, the Lagrange integrand and path constraints; *endpoint* `(x0, xf, v)` for the Mayer cost and boundary constraints. The base slots (t, x, u, v) are always passed, absent ones as `nothing`.

**Parameter λ (designed now, implemented later).** Extension arguments come after `v`, and only when declared: after `parameter!(pre, r)`, callbacks become `(t, x, u, v, λ)` and `(x0, xf, v, λ)`. Models without λ, and their callbacks, are unaffected because the slot does not exist. The getter `arguments(ocp)` returns the declared arguments in callback order, and `fix_parameter(ocp, λ̄)` returns the same problem with λ fixed to λ̄ (callbacks closed over λ̄, through the hook `map_functions`, see `dev-note.md`, 2026-12-06, finding 28), so a tool that ignores parameters can still treat a parametric model, for instance along a homotopy in λ.

### 3.2 Times

Initial and final times are each fixed (a value) or free (an index into v). They are stored in a registry of named time points, `t0` and `tf` first, so that interior times (fixed or free) can be added later and referenced by constraints or cost terms without changing the time model.

### 3.3 Dynamics

`AbstractDynamics`, with `FullDynamics` and `PartialDynamics` (pieces on any sets of rows, assembled into one in-place function at build; dev-note 2026-12-07). Other forms (implicit dynamics, for example) are new subtypes.

### 3.4 Objective

A criterion `:min` or `:max` and a set of terms, each an `AbstractObjectiveTerm`: `MayerTerm` g(x0, xf, v) and `LagrangeTerm` f⁰(t, x, u, v). Bolza is the presence of both. A cost at an interior time would be a new term.

### 3.5 Constraints

Each constraint kind is a type, reached from its symbol by `constraint_kind(::Val{:path})`. The five kinds of the reference API (`:state`, `:control`, `:variable`, `:path`, `:boundary`) are ordinary implementations of the interface below.

| Method of the kind interface | Role |
| --- | --- |
| `constraint_kind(::Val{s})` | maps the user symbol to the kind |
| `declare(kind, pre; kw...)` | checks and normalises arguments (ranges, bounds, `codim_f`), returns a declaration; the keywords are first checked by core against `accepted_keywords(kind)` |
| `requires(kind)` | arguments that must be declared first (for example `:control` needs `control!`) |
| `assemble(kind, decls, pre)` | at build: merges the declarations of one kind into one immutable block |
| `signature(kind)` | callback shape (path, endpoint, or a new one) |
| `show_math(io, kind, block, names)` | display, with the names of the problem passed explicitly |
| `kind_symbol`, `kind_issues`, `empty_block` | symbol of the kind; inconsistencies gathered at build; block of an absent kind (dev-note 2026-12-06, D7) |
| defaults | `requires`, `kind_issues`, `==`/`hash`/`copy` of declarations, `declaration_kind`, `block_kind` have generic methods; a missing required method is reported by name (dev-note 2026-12-06, P2) |

`PreModel` keeps an ordered `label → declaration` dictionary. `Model` keeps a `NamedTuple` of blocks keyed by kind, with only the kinds present, which is type-stable and costs nothing for absent kinds. Every block is read with accessors (`lower_bounds`, `upper_bounds`, `dimension`, `row_labels`, `rows(b, label)`, and `block_function` or `component_indices`); its fields are internal (dev-note 2026-12-06, P4, D-D).

Repeated box constraints on one component are merged: the bounds are intersected, a warning is issued (once, by `build`; `build(pre; warn=false)` is silent, and the editing functions report only merges the edit creates; dev-note 2026-12-06, P6), all declaring labels are kept as aliases, and an empty intersection is an error. This is the most forgiving behaviour that loses no information.

Later kinds use the same interface: interior-point constraints at registered time points, integral constraints, mixed state–control box constraints.

### 3.6 Definition

A slot `definition::AbstractDefinition` stores an abstract definition (an expression) produced by a parser that targets the functional API. OCM treats it as opaque: setter `definition!(pre, d)`, getters `definition(ocp)` and `has_abstract_definition(ocp)`.

## 4. Editing models

1. `PreModel(ocp)` reopens a built model, and `build(PreModel(ocp))` is equal to `ocp`.
2. On a fresh `PreModel`, setters follow the documented rules (each called once, except `constraint!`).
3. Redefining a component uses the keyword `replace=true` on its setter (for example `dynamics!(pre, f!; replace=true)`); without it, a second call is an error, which protects against accidental overwrites.
4. Constraints: `constraint!` adds, `remove_constraint!(pre, label)` removes, `update_constraint!(pre, label; lb, ub, f, rg)` changes one in place (`rg` for boxes: dev-note 2026-12-06, PR #6).
5. Changing a dimension with `replace=true` is allowed; whatever depends on it (dynamics, ranges of box constraints, free-time indices) is checked again at build.
6. Setters check only what they receive; `build`, and `validate(pre)` which returns a report without building, check global consistency and report every problem at once.
7. On built models, `add_constraint(ocp, kind; kw...)`, `remove_constraint(ocp, label)` and similar return a new `Model` (reopen, edit, build), so `Model` stays immutable.

## 5. Reader API

Getters are grouped by object, so that any consumer can read every part of a problem.

1. **Arguments:** `arguments`, `state_dimension`, `state_name`, `state_components`, and the same for control and variable (and parameter later); `time_name`.
2. **Times:** `times`, `initial_time`, `final_time` (taking `v` when free), `initial_time_name`, `final_time_name`, `has_fixed_initial_time`, `has_free_initial_time`, `has_fixed_final_time`, `has_free_final_time`, and the variable index of a free time.
3. **Dynamics:** `dynamics` (assembled in-place function), `dynamics_parts` (pieces of a partial definition).
4. **Objective:** `objective`, `criterion`, `mayer`, `lagrange`, `has_mayer_cost`, `has_lagrange_cost`.
5. **Constraints, generic:** `constraints`, `constraint_kinds`, `has_constraints(ocp, kind)`, `constraint_block(ocp, kind)`, `dim_constraints(ocp, kind)`, `constraint(ocp, label)`, `constraint_labels`; by label, `constraint_rows`, `constraint_bounds`, `constraint_function`, `has_default_label` (`dev-note.md`, 2026-12-06, features of CTModels restored).
6. **Constraints, by kind:** `path_constraints_nl`, `boundary_constraints_nl`, `state_constraints_box`, `control_constraints_box`, `variable_constraints_box` and their `dim_*`, written on top of the generic getters.
7. **Traits and predicates:** as in §3.1.
8. **Definition:** `definition`, `has_abstract_definition`, `expression` (same entry of `dev-note.md`; also `state_dimension`, `control_dimension`, `variable_dimension` of a pre-model).
9. **Consumer contract:** `unsupported_members(ocp; kinds, terms, dynamics, arguments)` and `check_supported` (throws), so that a consumer refuses the members it does not handle, which the reference getters do not see (`dev-note.md`, 2026-12-06, finding 25).

OCM owns its getters as generic functions (`state`, `control`, `variable`, `times`, `name`, `dimension`, `components`, `criterion`, `objective`, `dynamics`, …). Other packages add methods to them for their own objects instead of defining functions with the same names.

## 6. Exports and public API

OCM exports its user API: `PreModel`, the setters, `build`, `validate`, the editing operations, the getters, the traits and their predicates, and the exceptions. `using OptimalControlModels` is enough to write and read a model, and a package built on OCM can re-export these names. This includes `Model`, `AbstractModel`, `Issue`, `name`, `dimension`, `components` and `arguments`: OCM is designed on its own, names shared with other modellers are not a concern, and qualified names always resolve (dev-note 2026-12-06, P3: D-A undone).

The extension interfaces (argument kinds, constraint kinds, cost terms, dynamics forms) are public but not exported: developer API, documented on its own page.

**About `public`.** Julia 1.11 added the keyword `public`, which marks a name as part of the API without exporting it. It changes three things: `Base.ispublic` returns `true` for it; the REPL help no longer warns that the name is internal; and tools (Documenter's checks, ExplicitImports.jl) treat qualified use of it as legitimate. It changes nothing at run time. On Julia 1.10 (LTS, supported) the keyword is a syntax error, so OCM uses `Compat.@compat public ...`, which is a no-op on 1.10 and a real `public` declaration from 1.11 on. Compat.jl is a small general-purpose package, not part of control-toolbox, so independence is kept.

## 7. Errors

OCM defines its own exceptions: `OCMException`, with subtypes `IncorrectArgument`, `PreconditionError` and `InconsistentModel`, each with `reason`, `suggestion` and `context` fields so that messages say what is wrong and how to fix it. `build` gathers every inconsistency into a single `InconsistentModel`.

## 8. Package layout

| Submodule | Content |
| --- | --- |
| `OCM.Basics` | exceptions, traits and predicates, the generic functions `name`, `dimension`, `components` |
| `OCM.Arguments` | `AbstractArgument`, time, state, control, variable |
| `OCM.Times` | time-point registry, fixed and free times |
| `OCM.Dynamics` | full and partial dynamics |
| `OCM.Objective` | criterion, Mayer and Lagrange terms |
| `OCM.PreModels` | `PreModel`, setters |
| `OCM.Constraints` | kind interface, the five kinds, box merging (after `PreModels`, whose pre-model its `declare` reads: dev-note 2026-12-06, phase 4) |
| `OCM.Models` | `Model`, `build`, `validate`, `PreModel(ocp)`, getters (`validate` here, with `build`, which runs the same checks: dev-note 2026-12-06, PR #5) |
| `OCM.Editing` | editing operations on pre-models and models (dev-note 2026-12-06, PR #6) |
| `OCM.Display` | `show` for pre-model and model |
| `OCM.TestKit` | collection of test problems, round-trip and convention checkers, usable by any package that consumes models |
| `OCM.Quantum` | quantum models: `quModel`, its setters, getters and syntax, added to the functions of the other submodules, which do not name it (dev-note 2026-12-07, quantum models, submodule) |

Dependencies: OrderedCollections, DocStringExtensions, Compat, PrecompileTools (see `dev-note.md`, 2026-12-07), Logging (standard library, for `TestKit`), LinearAlgebra (standard library, for `OCM.Quantum`: dev-note 2026-12-08).

## 9. Documentation

The documentation uses Documenter with DocumenterVitepress, in the same style as OptimalControl.jl (https://github.com/control-toolbox/OptimalControl.jl, folder `docs/`): same `docs/make.jl` structure, same VitePress theme and configuration (`docs/src/.vitepress`: `config.mts`, `theme`, MathJax plugin, Julia REPL transformer), deployed with `DocumenterVitepress.deploydocs` from `main` with PR previews. While the repository is private (until the first beta), the site is previewed locally (recipe in `docs/make.jl`; dev-note 2026-12-06, after PR #1).

Pages:

1. home and getting started (a first model in ten lines);
2. tutorial: each setter, with the double integrator, a free-final-time problem and a control-free problem;
3. editing models (reopen, add, remove, update, replace);
4. specification: arguments, callback shapes and conventions, setters and their rules, getters, errors;
5. developer guide: adding a constraint kind (interior-point constraints as the worked example), adding an argument kind (the parameter λ), adding a cost term;
6. API reference generated from docstrings.

## 10. Roadmap

The repository exists (control-toolbox/OptimalControlModels.jl). Its `docs/src/` folder holds the Markdown sources of the documentation above; the specification of phase 1 lives there.

| Phase | Deliverable | Exit criterion |
| --- | --- | --- |
| 0 | This plan approved; repo created by jb | done |
| 1 | Specification page (`docs/src/spec.md`), docs skeleton in the OptimalControl.jl style, development notes | spec reviewed by jb |
| 2 | `Base` (aliases, exceptions, traits), `Arguments`, `Times` | unit tests |
| 3 | `Dynamics`, `Objective`, `PreModels` setters without constraints | tests of setter rules (order, once only, names) |
| 4 | `Constraints`: kind interface and the five kinds, box merging | tests per kind, including merging and labels |
| 5 | `Models`: `build`, getters, `PreModel(ocp)` | round trip on all test problems; Aqua and JET clean; `@inferred` on getters; no allocation when calling assembled functions |
| 6 | Editing operations and `validate` | add, remove, update and replace scenarios |
| 7 | `Display` | snapshot tests |
| 8 | `TestKit`: problems (double integrator, Goddard, free times, control-free, variable only, partial dynamics, every constraint kind, `:max`) with expected getter values; checkers | all problems pass |
| 9 | Documentation pages of §9; v0.1.0 registration | docs build and deploy |
| 10 | First extension, interior-point constraints, as the developer-guide example | added without editing existing files |

Phase 4 is the core of the design and should be reviewed before phases 5 to 7 build on it. The test problems of phase 8 can be written alongside phases 2 to 4.

**Development notes.** Phase 1 created `dev-note.md` at the root of the repo; since 2026-12-09 the team keeps it privately, outside this repository (jb), and the pointers "dev-note <date>" of this plan refer to it. It records everything discussed during development, dated and newest first: decisions that make the plan more precise or deviate from it (with the reason and the option rejected), questions asked to jb and their answers (or the recommended option taken after 15 minutes without answer), and findings worth keeping. When an entry changes the plan itself, `PLAN.md` is updated in the same PR and points to the entry.

## 11. Extensibility check

> Phase 10 (dev-note 2026-12-06, PR #10): the interior-point example needed, in core, the setter `time_point!` and the getters `time_point`, `time_points` (the registry of §3.2 had no setter), `declaration_keywords` (for `update_constraint!`) and a public `check_bounds`. The example itself lives in `test/extensions/`, outside the package.

| Extension | What is added | Change to existing code |
| --- | --- | --- |
| interior-point constraints | constraint kind, time points in the registry | none |
| parameter λ | argument kind, layout slot, `ParameterDependence` trait, `fix_parameter` | none beyond the layout rule of §3.1 |
| integral constraints | constraint kind (path shape) | none |
| cost at an interior time | objective term | none |
| implicit dynamics | dynamics form | none |
| multi-phase problems | phases as linked sub-models | separate study |

## 12. Decisions

1. Name: OptimalControlModels.jl, short OCM.
2. No dependency on any control-toolbox package; traits are defined in OCM.
3. Abstract definitions are stored in an opaque `definition` slot; the parser to the functional API is planned in `PLAN-abstract.md` (approved, dev-note 2026-12-07).
4. Built models can be reopened and edited.
5. Redefinition uses `replace=true` on setters.
6. Repeated box constraints are merged (intersection, warning at build, label aliases; dev-note 2026-12-06, P6).
7. Julia 1.10 (LTS) and later; `public` declared through `Compat.@compat`.
8. Documentation in the OptimalControl.jl style (DocumenterVitepress).
9. Everything discussed during development is logged in the development notes, kept privately by the team since 2026-12-09.
10. The submodule of aliases, exceptions and traits is `OCM.Basics`, not `OCM.Base`, which would shadow Julia's `Base` (dev-note 2026-12-06, D1).
11. `time_dependence!` is required before `build`, with no default (dev-note 2026-12-06, D2).
12. The kind-interface method `finalize` is named `assemble`, to avoid `Base.finalize` (dev-note 2026-12-06, D3).
