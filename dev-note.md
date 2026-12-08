**OptimalControlModels.jl — development notes**

Everything discussed during development, dated, newest first: decisions that make the plan more precise or deviate from it (with the reason and the rejected option), questions to jb and the answers (or the recommended option taken after 15 minutes without answer), findings worth keeping. An entry that changes the plan also updates `PLAN.md` in the same PR, with a pointer here.

## 2026-12-08 (what a coefficient uses)

- **`uses` is required when the coefficient of a term is a function**, in `hamiltonian_term!` and `update_hamiltonian_term!`. Without it, the function was taken to use everything: `is_drift` was then false for a term that does not use the control, without a word, and who reads the terms relies on it. `@def` is not concerned: it reads `uses` in the statement. This replaces the entry "What a function uses is kept as given". Rejected: a warning; a guess from a few values of the function, which proves nothing.
- **`check_conventions` reports an argument that a coefficient depends on and that `uses` does not give.** Rejected: to do it in `build`, which calls no function of the user.

## 2026-12-08 (constraints on the time and the variable)

- **Suggestion for `t ≤ tf`** (found by the code review of #50; recommended option taken after 15 minutes without answer): OCM suggested `t - tf ≤ 0`, which it refuses too for a `Model`. `t ≤ tf`, `0 ≤ t ≤ tf` and `t == tf` now give the reason at once. They are still errors. For a quantum problem, `t - tf ≤ 0` is accepted, and the suggestion is kept.
- **From the review of #51**: both halves of a double inequality are checked before two constraints are suggested, and an undefined name is reported first. The same corrections are in v0.1.0 (#51, into `release-v0.1.0`).

## 2026-12-08 (quantum models: the findings left, and the code review)

jb asked to treat the findings of the independent review that had been left for later, before the merge.

- **The operators of the block are accepted in `expectation`**, anywhere in a formula: `expectation(ψ(T), Z₁*Z₂)`. The argument is read once, as a local operator, so that its Hermitian test is no longer done at each call; this holds for a matrix too. The capture has a kind of site for it (`:prepared`), and the core two internal hooks, `read_argument` and `prepare`. Rejected: operators inside a generator around `expectation`, as the sum goes inside it.
- **An update that changes an operator** must also write again the costs and the constraints written with it, as the equation.
- **A constraint on the initial state alone is refused** in the three ways to write it: it is constant. Rejected: to accept it everywhere.
- **`v*t ≤ 1`** is a constraint of kind `:input` for a quantum problem. For a `Model`, it is still an error, whose message no longer says that it depends on the time only.
- **Errors of OCM** instead of those of Julia for wrong dimensions and levels, a vector of coefficients that is too short, the matrix of an operator that does not fit in memory, and the sum, the product or the quotient of a local operator with what has no sites. Left: `exp` of an operator, and `$Z` for a name that is not defined.
- **Code review**: a summand whose real constant is zero gives no term, as intended (`J[a, b]*Z[a]*Z[b]` with a sparse `J`); equal local operators have the same hash; an interior time that no constraint uses any more is removed by the next block; `update_constraint` can change a target into a bound, and the reverse; a local operator can be multiplied by `I`; the keys `:operators` and `:initial_state` are reserved with a quantum state only.
- **Interior times made by statements.** The definition records their names (not the times, whose values change with the type of the interval), so that those of the user, declared or removed with a setter, are never taken for them. A block removes those that no constraint uses, and puts them in the order of the constraints, as if the problem were written in one block; the new fixed times are named `t₁`, `t₂`, … in this order. Rejected: to recognise them by their names. Left: once the first of two fixed times is removed, the other keeps its name `t₂`, and the definition is not complete.
- **Size of a matrix in `expectation`**: checked when the block is run if the first argument is the whole state, and by each call for a part of the state or a constant.
- **Functions made from statements** are equal when they come from the same statement, with equal prepared operators.
- **New dependency**: LinearAlgebra, of the standard library, for `Quantum`.

## 2026-12-08 (quantum models in `main`, and the versions)

- **The quantum models go into `main` before v0.1.0 (jb)**, with a beta in ct-registry. v0.1.0, the first version in General, stays without them: it has the content of `release-v0.1.0` (#20), that is of `main` at 8bb5bea and the changes that its review asks for. Rejected: to wait for the registration of v0.1.0.
- **`main` is no longer merged into `release-v0.1.0`.** A correction for v0.1.0 is made on that branch, then taken into `main`. The version is registered from a commit of that branch, not from `main`. This replaces the end of the entry on the release in two pull requests.
- **Numbers** (`REL1` and `REL2` of ct-conventions): the beta is v0.0.4-beta, since each version must be above all those already released: a beta numbered 0.1.1 or 0.2.0 now would forbid 0.1.0 afterwards. After v0.1.0, the quantum models are a new feature without a breaking change, so they come in a 0.1.z, not in 0.2.0: 0.1.1, or 0.1.2 if a 0.1.1-beta comes before it. Only a breaking change would give 0.2.0.

## 2026-12-07 (quantum models, independent review: decisions of jb)

- **`n1` is an error when it is both an operator on a site and a value defined outside the block**; it was silently the operator. `n₁` and `n[1]` are always the operator, `$n1` the value. Rejected: no ASCII digits at all.
- **An update that replaces or removes an operator of the Hamiltonian must write the equation again.** It kept the former terms without a word. With the setters, nothing changes: the terms hold their matrices, as documented. Rejected: to read the recorded equation again, since its aliases and the values of the user are no longer known.
- **Names**: `TransferInfidelity` (was `StateTransfer`), as `transfer_infidelity`; `Expectation` and `expectation` (were `Population` and `population`), since any Hermitian matrix is accepted; `hamiltonian_coefficients` (was `coefficients`), as the other getters of the Hamiltonian. `ladder_matrix` is kept.
- **A strict target whose norm cannot be reached is refused**: the columns of the state have norm 1, so that the norm is 1 on all the rows, and at most 1 on some of them. The functions `gate_infidelity` and `transfer_infidelity`, called on arrays, do not check it.
- **`I` is accepted as a target** for a square state: strict target, and second argument of the two infidelities.
- **A tuple of matrices is accepted for as many operators**, `(X, Y, Z) = (σx, σy, σz), operators`. This replaces the message on `spin_matrices(2)` of a previous entry.
- **No sentence on solving methods** in the page and in the documentation of the types.
- **The identity given as a matrix is equal to `I`** as the initial value of a model. This replaces the remark of the next entry.
- **Names such as `x1` beside a state `x` are left** as they are, as in the core.

## 2026-12-07 (quantum models, independent review: messages)

An independent review of the quantum models found no error in the mathematics, and 25 points. This entry is about those that do not change what is accepted, except names of operators that could not be used.

- **The suggestions of "not Hermitian" can be followed**: a complex constant goes with the operator, `u(t)*(im*a₁ + (im*a₁)')`, and a complex coefficient `c` with its conjugate is written `real(c)*(A + A') + imag(c)*im*(A - A')`. The message on a coefficient that is not real gives its formula.
- **A real factor next to `-im`** (`-im/ħ * H * ψ(t)`, `im*ħ*ψ̇(t) == …`) has its own message. It is accepted only when its value is 1: the equation has one form, and the factor goes into the Hamiltonian.
- **Operators cannot be named `im`, `I`, `∑`, `sum`**, nor have a name that is not an identifier.
- **Left as they are**: the terms returned by `hamiltonian_terms` are those of the model, as its documentation says, since a copy at each call would cost; `I` and the matrix of the identity are different initial values, as the second has a number type.
- **The functions of the core to which `Quantum` adds methods are listed by a test**, so that a new one is a visible change.

## 2026-12-07 (quantum models, declaration of the operators)

- **`operator` and `operators` are the same word** (jb asked whether the declaration was clear): the page now says it, and what stands before this word.
- **Two messages give the form to write**: a tuple of matrices as the source of operators, as `spin_matrices(2)`, and a name with a site that is not defined, as `X₁` when `X` was not declared.

## 2026-12-07 (quantum models, test problems, tutorial, precompilation)

- **Blocks of quantum problems are precompiled** (`QuantumWorkload`): the first one of a session takes about 0.6 s instead of 6 s on Julia 1.10, and 40 summands 0.5 s instead of 1 s.
- **The quantum test problems are in `Quantum.QuantumTestKit`**, with its own `problems` and `problem`: those of `TestKit` stay for a `Model`, so a consumer that does not know the quantum models is not given any. The checkers are the same.
- **The test problems have solutions** (code review): a first gate had only terms that commute with `Z₂`, so its target could not be reached, and a first transfer in free time cost less and less as the time grew. The tests now check that the gate is controllable, and that the two other targets are reached.
- **`check_getters` looks for the getters in the modules of the model** (`getter_modules`, internal).
- **The tutorial is a page of its own**, whose blocks are run when the documentation is built.

## 2026-12-07 (quantum models, records and display)

- **The records needed no change**: `expression(q)`, read again by `@def`, defines the same problem, also after an update of the operators, the sites, the dynamics, the cost or the constraints. The order of the statements can change, as for a `Model`, since the declarations are applied first.
- **The display has the layout of a `Model`**, with the initial value, the names of the operators (an update can use them) and the terms of the Hamiltonian: label, coefficient, sites. Above 12 terms, the first 11 are shown. The example of the page, which had another layout, is now the text displayed.
- **The text of a coefficient** (code review) has the values of the indices of the sums (`u[3](t)` for `u[2a - 1](t)`), and is shown as long as the statement of the dynamics holds. Otherwise the display lists what the coefficient uses, `a(t, u(t))`, as for a function given by hand.

## 2026-12-07 (quantum models, submodule)

- **The quantum models are a submodule, `OptimalControlModels.Quantum`** (jb, 2026-12-07). It exports its names, and OCM no longer does: users add `using OptimalControlModels.Quantum`. Its files are in `src/Quantum/`.
- **The core does not name the submodule** (a test checks it). It calls functions with a default for a real state, to which the submodule adds methods for its types: the state (`state_issues`, `freeze`, `equation!`, `nonlinear_constraint!`, …), the parts of a pre-model (`AbstractPart`), and `Val` of a word for the syntax (`read_space`, `read_role`, `read_call`, `read_dynamics`) and for the keywords of `objective!` (`cost_term`). Rejected: tests such as `is_quantum` in the core, as before.
- **These functions are internal**, neither exported nor public, until a second submodule needs them.
- **A `PreModel` holds its other declarations in one field, `parts`**, instead of one field for the operators and one for the initial state. An absent part has no entry.
- **What stays in the core**: the interior times in a statement and the entries of an array, behind traits that are false for a real state.
- **An unknown keyword of `objective!` is an `IncorrectArgument`**, and no longer a `MethodError`, since the keywords are now found by methods.

## 2026-12-07 (quantum models, abstract syntax)

- **How much of a Hamiltonian is captured** was decided by a measure, with a limit of 2 s for the first run of a block with 40 summands. One function for each node of the formula: 3.9 s (Julia 1.10) and 3.6 s (1.13); functions for the factors only: 1.3 s and 1.4 s. Hence only the factors are captured, and the algebra of the operators is done when the block is run, by compiled code (`Hamiltonians.jl`).
- **As implemented**, 40 summands take 1.1 s (1.10) and 0.9 s (1.13) after a first quantum block, and a chain of 10 sites 0.4 s. A first version took 3.2 s: the setters were compiled again for each coefficient, and `u₁(t)` had a function of its own. A single component of the control or of the variable is now read without one (`Entry`), so the coefficients `u[k](t)` have one type. The first quantum block of a session takes 5 to 6 s, as no quantum block is precompiled yet.
- **Constant summands on the same sites are added when one of them is not Hermitian** (`J*a₁'*a₂ + J*a₁*a₂'`). The other summands give one term each, in the order written.
- **Real constants go into the coefficient, complex ones into the matrix**, so that coefficients are real.
- **The kind of a constraint follows from what it reads**: the state at `t`, the control without the state, the variable only, the initial state, or one final or interior instant. An interior time is declared by the constraint when it does not exist.
- **A value that is complex is an error when the function is evaluated**, with the statement in the message: `ψ(T)'*P*ψ(T)` needs `real(…)`.
- **A function of the user named as a functional wins** (`population`, for instance): a call is read as a functional only if its name is that of OCM.
- **The parser tests are unchanged, except the testset of the reserved words**: `operator` and `operators` now have a meaning, and the message says that the problem has no quantum state. The replay of CTParser gives the same counts (623 of 647, and 87 of 376).
- **A pre-model whose Hamiltonian has numbers only as coefficients is autonomous**, without a call to `time_dependence!`.
- **The record of a Hamiltonian holds the operators with which it was made** (code review). After `n = …, operator, replace`, the terms keep the former matrix, so the statement of the dynamics no longer holds, until it is written again.
- **Interior times and statements** (code review): a statement with an interior time no longer holds when the time interval is declared again, since `ψ(1)` may then be the final state. A definition with interior times is complete when its block gives the same times with the same names. Removing a constraint leaves its interior time, as in the functional API; the definition is then not complete.
- **A site does not depend on the problem** (code review): `X[v₁]` is an error, as a name of the problem in the range of a sum, and not the value of the user with this name.

## 2026-12-07 (quantum models, costs and constraints)

- **Functionals are objects, equal by value** (`GateInfidelity`, `StateTransfer`, `Population`), whereas functions are compared by identity: two models that declare the same gate are equal. The terms of a cost now compare their functions with `isequal`, as the constraints did.
- **`map_functions` leaves the functionals unchanged**: they are data of the problem (abstract type `AbstractFunctional`, in `Basics`).
- **A functional as the function of a `:point` constraint is kept as given in the declaration**, `constraint(qu, label).f`, and made in place in the block and in `constraint_function`. A method `F(val, q, v)` was not possible: it has as many arguments as the Mayer cost `F(q0, qf, v)`. For the same reason, a functional is refused as the function of the other kinds, where it would write nothing.
- **A functional is accepted as `lagrange`**, since the state is the second argument of an integrand as of a Mayer cost. Its size is checked by `build` there too.
- **A population with a local operator never forms the full matrix**: it uses the product by rows of `dynamics(qu)`.
- **Strict target**: the declaration keeps the complex target (`equals`) next to its real bounds, so that an edit and a consumer read it as it was given.
- **`block_function(block, label)`** for the kind `:point` (jb): each label has its own instant, so there is no function of the whole block.
- **`:input`, `:static` and `:point` can be declared before the state**, except a target, which needs the size of the state. `build` checks that the state is a quantum one.
- **`remove_initial_state!`** (jb): a pre-model can go back to a real state. A part of a local operator that is zero to rounding is dropped, now also in the specification (jb).
- **Not done yet**: the abstract syntax, the records and updates, and the final display.

## 2026-12-07 (quantum models, functional API)

- **Two types of models, one pre-model**: `build` returns a `quModel` when the state is declared with `quantum_state!`, a `Model` otherwise. The shared getters and editing functions take `AnyModel`, the union of both.
- **A form of dynamics says which state it needs** (`is_quantum(d)`, `false` by default), so that `build` does not list the forms.
- **`HamiltonianTerm` does not have the type of its coefficient as a parameter**: the terms of a model are a vector of one concrete type, and `hamiltonian_term(qu, label)` is inferred. Speed comes from `coefficients(qu)`, where the coefficients are grouped by type. Rejected: one type per term, with a tuple or a vector of abstract element type.
- **What a function uses is kept as given**, and resolved in the model only: after an edit that adds or removes an argument, a function given without `uses` is resolved again. A new coefficient given to `update_hamiltonian_term!` without `uses` is taken to use everything, rather than what the old one used: too much is safe, too little is not.
- **`replace` with the label `l`** replaces the term `l`, or all the terms `l_1`, `l_2`, … that a local operator gave with this label. A term remembers this label (code review: finding them by their names deleted terms declared apart).
- **Parts that cancel up to rounding** in a local operator are dropped, as those that are zero, and the test of Hermitian parts is relative to the norm of the whole operator (code review: `0.1L + 0.2L - 0.3L` was refused).
- **Values are real**: `constraint_function(qu, label)` returns real values although the state is complex, and a coefficient that returns a complex number is an error in `dynamics(qu)` too.
- **The default initial value (the identity) is not stored**, and a model where it is declared is equal to one where it is not. `I` is kept as such, so that a propagator on 30 sites can be described.
- **The default names of the entries of a vector are recognised, not listed** (`component_index`), since there can be many of them.
- **Compilation** (Julia 1.13): about 20 ms per distinct function in `build`, and as much at the first call of `coefficients` and of `dynamics`. Functions of one type (a loop over the sites) count once: a chain with 120 coefficients of one type takes 0.04 s. No other storage is needed for now.

## 2026-12-07 (abstract syntax, coverage of CTParser)

- **Question of jb**: what was previously done in CTParser, open issues included, must be covered. The replay of its functional tests was recorded; its other problems, its tests of ranges (pull request 251) and its issues were not. They are now in `test/ctparser/coverage.jl`, run with the test suite, and in `legacy.md` §9.
- **Syntax only (jb)**: the problems of its ExaModels tests are read and evaluated; nothing depends on a modeller, a solver or a method.
- **Scalar bound on a vector (jb)**: stays an error (CTParser issue 400). Rejected: applying it to each component.
- **`x₁(t) ≤ u(t)` (jb)**: stays an error (CTParser issue 401).
- **Extensions (jb)**: what the issues ask and OCM does not have is listed in `PLAN-abstract.md` §9.
- **Found**: `x[2:end](0)` was displayed as `x[2:var"end"](0)`. Fixed.
- **GPU (jb)**: outside OCM, which describes problems (CTParser issue 444).

## 2026-12-07 (abstract syntax, independent review and merge)

- **Release of v0.1.0 in two pull requests (jb)**: after jb's go, #20 is merged with its texts only (README, documentation, notes), then a pull request `release/v0.1.0` changes `Project.toml`, `CHANGELOG.md` and `BREAKING.md`. The release gate of control-toolbox refuses any other file in a release pull request. Rejected: merging #20 as it is, without the gate.
- **No mark after an alias (jb)**: `a = b, replace` and `a = b, remove` (whatever follows the word) are errors. They were read as an alias of a tuple that holds the function of Julia, so that nothing was replaced, silently; refusing them after v0.1.0 would be breaking. `$replace` gives the function.
- **Reserved words**: `a = b, operator` and `a = b, operators` (whatever follows the word) are errors, reserved for a later extension. They were read as an alias of a tuple; reserving them after v0.1.0 would be breaking. `a = (b, operator)` is the same expression for Julia, so it is refused too; `$operator` gives the value of the user.
- **Order of the merge changed by jb**: independent review (R2, by Fable, from a session of its own), decisions of jb on its findings, fixes, then merge of `abstract-syntax` into `main` and a new beta in ct-registry, without waiting for the registration of v0.1.0. It replaces the choice of `PLAN-abstract.md` §13, decision 6. The registration itself still waits for jb's explicit go.
- **v0.1.0 includes the parser (jb)**: after the merge into `main`, `main` is merged into `release-v0.1.0` (#20).
- **Blocks read as another problem** (R2, findings 1, 2, 5, 6): they are now errors, rather than guesses. Parentheses after a formula are its time, never a product: Julia reads `x(t)(1 - x(t))` as a call, and reading it as a product would give two meanings to `(e)(a)`. An alias cannot have a name of the problem, also in an update. An interpolation is a value, not a label or a name; labels computed at run time can be added later. Only the slices of the state, of the control and of the variable are views (rejected: copies everywhere, which allocate).
- **Time dependence read from the functions** (R2, findings 4, 15). It was inferred from the records of a pre-model, and frozen by `build`: a function of the time added to a model of `@def` left it autonomous. A function made from a statement now says whether it reads the time. Consequence: `add_constraint(ocp, :path; f)` on a model of `@def`, with a function given by hand, asks for `time_dependence!` (through `rebuild`); a function of the endpoints does not. `map_functions` keeps the time dependence. A model also keeps what was declared, if anything, so that adding then removing a statement with the time gives back the same model (code review of #40).
- **Arguments that change** (R2, finding 3). A function made from a statement holds the dimensions for which it was written; `build` refuses it when an argument that it reads was removed or has another dimension. Rejected: refusing every statement on an argument declared again, since a statement on components that remain is still right.
- **Public names** (R2, findings 9, 12): the modules `Syntax`, `Resolution`, `Definitions` and `Abstract` are no longer public, nor is the hook `inferred_time_dependence`, removed. New: `has_complete_definition`.
- **Errors** (R2, findings 7, 8, 16, 17, 18): every slip of the report gives an error of OCM with the statement, its line, and a suggestion that works when followed. An exception of a setter that is not of OCM becomes an issue of the block. Misuses of the macros (`@def ocp begin … end`) throw when the code is run, as the errors of the statements do.
- **Undefined names** (R2, finding 13): a warning when the block is run, not an error, and only for a name used as a value or evaluated at a time (`x_2(t)`): the collection of OptimalControlProblems.jl often defines `dynamics(x, u)` after the block that uses it. Not done: warnings for `v1` defined by the user beside `v ∈ R²`, and for unused aliases, which are legitimate in most cases.
- **Compilation** (R2, finding 14): a workload run at precompilation (`src/Workload.jl`), and setters that are not compiled again for each function. New dependency: PrecompileTools, light and standard; the alternative, a list of `precompile` calls by hand, missed most of what is compiled and has to follow every change. Precompiling the package takes about 40 s. Figures (Julia 1.13, seconds, before and after): first block of a session 5.5 and 0.5, its display 1.3 and 0.4, first update 0.4 and 0.2, a block with 50 nonlinear constraints 5.3 and 3.4. What remains is mostly the compilation of one function for each statement.
- **Variables outside the block as times** (R2, finding 11; jb: an error). With `t = 1.0` outside the block and `s ∈ [0, 1], time`, `x₁(t) ≤ 1` was read as a constraint on the final state. A variable is now a time only if it is in the declaration of the time (`T` in `s ∈ [0, T], time`), or written `$t`. An alias `t = 1` inside the block is still accepted when the time has another name, and an error when it has the same. Rejected: accepting the block and displaying `x₁(tf) ≤ 1`.
- **Documentation**: the three problems of the tutorial are now also written with `@def`, and the page on reading a model shows the statements that a model keeps.

## 2026-12-07 (abstract syntax, phases 7 and 8)

- **Replay of CTParser** (v0.9.7): 623 of the 647 assertions on the syntax pass; every other one has its reason in `legacy.md` §9. The scripts are in `test/ctparser`, run by hand.
- **Collection of OptimalControlProblems.jl** (jb): the 22 problems are parsed without a change, and 19 of 19 scalar versions agree with the vector ones.
- **Taken from the tests of CTParser**: better suggestions for a control at a fixed time, and for a bound that depends on the problem.
- **Left for jb**: the independent review, then the merge of `abstract-syntax` into `main` after the registration of v0.1.0.

## 2026-12-07 (abstract syntax, phases 5 and 6)

- **Records are checked when read**, not when a setter is called: the setters know nothing of the statements. A record holds what it made, the meaning of its names and, when it uses them, the initial and final times. Rejected: the text carried by the function itself, which would still show `x(0)` after the initial time has changed, or `u(t)` after the control has been renamed.
- **`expression(ocp)` can be given back to `@def`**: a label given by default is written out when the block would give another one.
- **Removals are applied first** in a block, so that a label can be removed and used again, in any order.
- **Time dependence** is inferred when it is read (`inferred_time_dependence`), not stored by the block: a stored value would still say "autonomous" after a setter has added a function that depends on the time (found by the review of #36).

## 2026-12-07 (abstract syntax, phases 1 to 4)

- **Phases 1 to 4 in one PR**: the specification page, `Syntax`, `Resolution` and `@def` only make sense, and can only be tested, together.
- **The problems of OptimalControlProblems.jl** are part of the tests of the plan, and a connection with ModelingToolkit is planned as a later extension (jb). Result with `@def`: the 22 problems are parsed, and the 19 that have a scalarised version give the same values as it.
- **Aliases in any order**, like the declarations. The plan asked for a definition before the use; an alias used before would silently have been read as a name of the user (found with the tests of CTParser). An alias whose names are hidden by a local name (`a = q(t)`, then `sum(a for q in …)`) is an error, for the same reason.
- **Box constraints on any vector of components** (`rg=[3, 1]`), as for the dynamics: `x[[3, 1]](t) ≥ b` is a box.
- **Code of a block**: the statements are data made at expansion; at run time, a block only makes one closure per formula, and a single one for all the small expressions (arguments, rows). Julia lowers a function in a time that grows with the square of its number of closures: 40 problems in one function took 13 s, now 6 s.
- **Compilation time**, for a problem of 10 statements: 0.40 s, and 0.35 s with the functional API (0.57 s before: the generic `copy` of a nonlinear declaration was compiled for each function, and is now written out). First use in a session: 4.6 s (11.8 s without precompilation).
- `Unicode`, a standard library, is a new dependency: it removes the dot of `ẋ`.

## 2026-12-07 (dynamics on any set of rows)

- **`dynamics!(pre, rg, f!)` accepts any set of distinct rows** (jb asked that the dynamics can be given on a subset of coordinates): `1:2:5`, `[1, 3]`, `[3, 1]`, the buffer being in the order of `rg`. Consecutive rows are still stored as a `UnitRange`, others as a vector, copied on the way in and out. Rejected: one piece per row, which would evaluate a function of several rows once for each.

## 2026-12-07 (plan of the abstract syntax)

- **Request (jb).** A full plan, without implementation, for a parser from the abstract syntax to the functional API, from a blank page, that replaces CTParser; interior points and parameters left out for now; assess macros, `eval` and the update of models. The plan is `PLAN-abstract.md`; its decisions are in §13.
- **Decisions (jb, 2026-12-07).** Option (a) for 1 to 5; for 6, start now, in autonomous mode. The phases are merged into the branch `abstract-syntax`, not into `main`, so that v0.1.0 (#20) is released without the parser; that branch goes into `main` after the registration, on jb's go.
- **Dynamics on any set of rows (jb asked for a subset of coordinates).** `dynamics!(pre, rg, f!)` accepts one row or consecutive rows only; it will accept any set of distinct rows, as will `∂(x[rg])(t) == e`.
- **Scope (jb).** The generation of code for a modeller is not considered. `@init` belongs for now to the OptimalControl.jl hierarchy, to be discussed later. The parser is independent of the release of v0.1.0 (#20), which it does not touch. Removed from the first version of the plan: the functions meant for such generators (out-of-place values, dependencies).
- **Finding: names can be resolved at run time without `eval`.** A prototype (not kept in the repository) gives the same speed as closures written by hand, without allocation, for about 20 ms of compilation per statement instead of 8 (Julia 1.10 and 1.13). The resolution must not be specialised on the statement: without this care, 190 ms.

## 2026-12-07 (changelog)

- **`CHANGELOG.md` and `BREAKING.md`.** Required by the conventions of control-toolbox (`CHG1`), and filled by its release procedure. Asked to jb at 00:20; recommended option taken after 15 minutes without an answer. Rejected: no such files in OCM, with an exception recorded here.
- **Order of a release.** After the merge, the tag and the GitHub release come first, then one registration comment on a release issue.

## 2026-12-07 (findings 24, 25 and 28 before v0.1.0; v0.0.2-beta)

- **Merged before the registration (jb).** Everything that can be merged before the General registry is merged, to publish a new beta. The three pull requests kept for after v0.1.0 only add functions (#21 `map_functions`, #22 the hooks of `check_conventions`, #24 `check_supported`), so they will be in v0.1.0. This replaces the decision of 2026-12-06 to merge them after it.
- **v0.0.2-beta in ct-registry.** Each release takes a new number, and a stable version never takes the number of a beta (`REL2` of ct-conventions): 0.0.2-beta follows 0.0.1-beta and keeps 0.1.0 free for the General registry.

## 2026-12-07 (margin for Codecov)

- **`codecov.yml` (jb).** The coverage of the lines changed by a pull request may be 3 % below that of the package. Julia evaluates methods that return a constant at compile time and never counts them as run, so a small change with two of them failed the check (#22). The coverage of the whole package keeps its rule, without a margin.

## 2026-12-06 (finding 28, a hook on all callbacks)

- **Decision (jb, 2026-12-06).** Findings 24, 25 and 28 of the Fable review are done after v0.1.0, on separate branches from `main`, merged only once v0.1.0 is registered; 28 first.
- **`map_functions` (finding 28).** One generic `map_functions(w, x)` (in `Basics`, public): `x` with each callback `f` replaced by `w(f)`. Methods for `FullDynamics`, `PartialDynamics`, `MayerTerm`, `LagrangeTerm`, `ObjectiveFunction`, `NonlinearDeclaration`, and `BoxDeclaration` (a copy: no callback); results share no mutable state with their input; an extension adds its own (the interior-point example does). `map_functions!(w, pre)` maps the dynamics, the objective and every declaration in place (positions kept), all-or-nothing: everything is mapped before anything is assigned, so a family without a method leaves the pre-model unchanged; `map_functions(w, ocp)` is `rebuild` of it. `fix_parameter` will be `rebuild` with `map_functions!` and the removal of the parameter. The fallbacks of `AbstractDynamics`, `AbstractObjectiveTerm` and `AbstractConstraintDeclaration` throw an `IncorrectArgument` naming the method to define. Rejected: a silent identity fallback (the finding is precisely that callbacks of other families are left untouched), and a fallback reading a field `f` (it assumes a layout the interface does not impose). The abstract definition is kept; the caller resets it with `definition!` when it no longer matches.

## 2026-12-06 (finding 24, `check_conventions` for every family)

- **Hooks (finding 24).** `TestKit.check_conventions` visits every term of the objective and every constraint block, through three public hooks of `TestKit`: `term_callback(term)` → `(f, shape)` (Mayer, Lagrange); `block_callbacks(block)` → vector of `(what, f!, rows, shape)` (nonlinear blocks: one entry; boxes: none); `sample_arguments(shape, ocp)` → the argument tuple (path `(t, x, u, v, e...)`, endpoint `(x0, xf, v, e...)`, one sample per extension argument from its dimension). A term, block or shape without a method gives an issue "… not checked: no method of TestKit.<hook>", instead of being skipped. The interior-point example has its hooks in `test/extensions/InteriorPointTestKit.jl`, loaded after a test of the "not checked" report. Rejected: putting `sample_arguments` on the kind interface in `Constraints` (it is test tooling, not part of describing a problem), and reading a field `f` of unknown blocks (no layout is imposed).

## 2026-12-06 (finding 25, a consumer contract)

- **Consumer contract (finding 25).** `unsupported_members(ocp; kinds, terms, dynamics, arguments)` returns, as issues, the members of a model outside what a consumer handles (constraint kinds by symbol, cost terms and dynamics forms by type, extension arguments by key); `check_supported(ocp; …)` throws an `IncorrectArgument` listing them. The defaults are the reference API (`REFERENCE_KINDS`, `REFERENCE_TERMS`, `REFERENCE_DYNAMICS`, public; no extension argument), so `check_supported(ocp)` is the check of a consumer written for the reference API; each keyword replaces its default (splat it to add to it), and takes one member or a collection (kinds and argument keys as symbols or strings). Spec: new section "Consumer contract" under the getters; the reading page uses it. Exported (user API, alongside the getters). Rejected: making the reference getters throw on extension members (they stay total and cheap; the consumer decides), and a trait on the model type (the members are open families, a list is what a consumer can state).

## 2026-12-06 (recap of the coverage of CTModels)

- **Request (jb, 2026-12-06).** A full and honest recap in `legacy.md` of what is covered, with the count of everything, the reason of each test that does not pass, and what is new and better. jb also confirmed three differences: keywords equal to `nothing`, `variable!(pre, 0)`, and the rejected bounds, empty constraints, `ind0 == indf` and infinite times.
- **Replay of the tests of CTModels.** Its 26 test files on the description of problems run unmodified on OCM, through a layer that translates names and forms: 873 assertions of 1312 pass, and each of the 439 others has its reason (`legacy.md`, §1). The scripts are in `test/ctmodels/replay`, so that the count can be made again; they are run by hand, and CTModels stays out of the dependencies, tests included.
- **Found by the replay, and fixed.** The parts of a problem (arguments, times, objective, assembled functions) were displayed with the types of all their fields; they have a display on one line. The result of `constraint_rows` was not inferred.

## 2026-12-06 (features of CTModels restored; legacy.md)

- **Decision of jb (2026-12-06).** A feature of CTModels is restored when it is better with it, never for legacy reasons alone; every difference in the description of problems is listed with its reason in `legacy.md`, which will also serve for CTParser.
- **Restored.** By label: `constraint_rows`, `constraint_bounds` (after the merge of the boxes), `constraint_function` (out of place), `has_default_label`. `expression`. The dimensions of a pre-model. The criteria `:MIN` and `:MAX`, stored as `:min` and `:max`.
- **Form.** `constraint(ocp, label)` still returns the declaration, used to edit a model. Rejected: the tuple `(kind, f, lb, ub)` of CTModels. Default labels are recorded in the pre-model and in the model, and do not count in the equality of models. Rejected: labels made by `gensym`, which cannot be typed and make equal problems differ.
- **Not restored: keywords equal to `nothing` where the kind of constraint does not use them.** Ignoring them would weaken the check that finds misplaced keywords, for the sole benefit of the programs that generate calls. Also left out: `variable!(pre, 0)`, the aliases, the Hamiltonians, `build_examodel`.

## 2026-12-06 (warning on merged boxes after an edit)

- **Bug fixed (found by the review of #27).** `rebuild` and the editing functions on models report only the merges of boxes that the model did not have. A merge was identified by its kind and labels, so two labels already merged on one component were merged on another one without a warning. It is now identified by its kind, component and labels; a merge that loses a label is not a new one.

## 2026-12-06 (README, coverage, code style)

- **README on the model of OptimalControl.jl (jb, 2026-12-06).** Same table of badges and sections. Left out until there is something behind them: the stable documentation, the package evaluation and the downloads (added with the registration of v0.1.0), the citation (no DOI).
- **Coverage and code style in CI, standalone.** `Coverage.yml` sends the coverage to Codecov; the job "Code style (Blue)" of `CI.yml` fails when the code is not formatted. Rejected: the shared workflows of CTActions, as for CompatHelper (the package stays independent); their formatter opens a pull request every day instead of checking each one.
- **The whole code is formatted once**, in a commit of its own, with JuliaFormatter 2.14.12. `.JuliaFormatter.toml` gave the Blue style from the start, without a check.

## 2026-12-06 (coverage of CTModels)

- **Request (jb, 2026-12-06).** Check that OCM covers the API, types and contracts of CTModels, say what is lost, and port its functional tests as an additional coverage (for instance the name validation).
- **Tests ported, not run from CTModels.** `test/ctmodels` holds the tests of the problem-description part of CTModels v0.21.4, adapted to the conventions of OCM, the list of its 123 exported names with their place in OCM, and the differences. Rejected: CTModels as a test dependency (strong rule: no control-toolbox package), or its test files run unchanged (they read internal fields, and pass vectors where OCM passes scalars).
- **Both packages run side by side, once, outside the repository.** Name validation: same answer, down to the type of the exception, on 71824 pairs of setter calls. Times, constraints, merged boxes, pieces of dynamics: the same values wherever both accept; the differences are in `test/ctmodels/differences.jl`, apart from the types of some exceptions.

## 2026-12-06 (project rule: OCM leads)

- **OCM leads (jb, 2026-12-06, 16:04).** Asked whether OCM keeps the CTModels convention for dimension-1 arguments: CTModels callbacks receive vectors (CTDirect passes length-1 views), scalars appearing only at the user-facing edges (DSL, CTFlows wrappers, solution functions, initial guess); OCM passes scalars to callbacks throughout (PLAN §3.1). jb: this is what he wants, and the general rule is to do what is best in OCM. CTModels and CTParser will be updated and partly replaced by OCM; any adaptation needed to integrate with OptimalControl.jl is done in the OptimalControl.jl / control-toolbox hierarchy, keeping OCM clean and solver agnostic. Recorded in `CLAUDE.md` and as PLAN §2.5. Rejected: aligning OCM on CTModels' vector convention for compatibility.

## 2026-12-06 (P7: docs, spec and release infrastructure; findings 29, 30, 31.2-31.5, 14)

- **Spec (finding 29).** Once-only rule covers `time_point!` and `argument!` (once per name or key); `t0`, `tf` are fixed names; the list of build checks completed (interior times, shared free-time index, kind symbol clash, issues of extension kinds) and states that callbacks are not called; families are new subtypes with methods (only constraint kinds are registered under a symbol); `box_argument` in the interface table. Items 5-11 were fixed with the earlier groups.
- **Docs (finding 30).** The editing example now shows `validate` reporting a box outside a smaller state, the `InconsistentModel` printed by `build`, and `TestKit.check_conventions` catching a dynamics left short by a change of dimension. New page "Reading a model" (callbacks with scalar arguments, the type-stable pattern, free times, block accessors, element types, what to check before trusting a model) with a non-autonomous `:max` example. `show` for blocks and declarations (text/plain: the formulas; compact: type, kind, rows). Tutorial ends with `check_conventions`.
- **Smaller things (31.2-31.5).** Default-label reuse and update limits (label, kind, `rg` with its bounds) on the editing page and in the `update_constraint!` docstring. CI: a downgrade job on Julia 1.10 (`julia-downgrade-compat`, lowest `[compat]` bounds). Docs assets loaded from control-toolbox.org (stylesheet, site banner script): kept on purpose: CLAUDE.md asks for docs in the OptimalControl.jl style, the package lives in the control-toolbox organisation, and these are docs assets, not package dependencies. Rejected: vendoring them (they are the site banner of control-toolbox.org, maintained there). Confirmed by jb (2026-12-06, 11:19).
- **Registration infrastructure (finding 14).** TagBot (with the organisation's `DOCUMENTER_KEY`, so that a tag triggers the versioned docs) and CompatHelper (standalone, not the control-toolbox shared action, to keep the package independent of control-toolbox). Version bump and README stay for the registration PR.

## 2026-12-06 (P6: setter correctness; findings 18, 20, 21, 22)

- **Warnings once (finding 18).** `build(pre; warn=true)`; `rebuild` (hence `add_constraint`, `remove_constraint`, `update_constraint`) builds with `warn=false`. The merge warning moved from `assemble` (interface method, no keyword) to `build`, which reads merged rows from `row_labels` of box blocks. Rejected: a keyword on `assemble` (changes the kind interface).
- **Review of PR #18.** `rebuild` reports the merges an edit creates (those not in the model edited), PLAN §3.5 and item 6 updated; bounds and fixed times that overflow the common float type are rejected; interior fixed times take the float type of `t0`/`tf` (also the ones `time!` keeps); `initial_time(ocp, v)`/`final_time(ocp, v)` check a scalar `v` only for a free time; empty labels and kind names rejected; `rows` docstring says box rows may be unsorted.
- **Row order (finding 20).** `rows(block, label)` of a box label follows its declaration (`rg` order); the block rows stay sorted by component.
- **Bounds (finding 21).** `check_bounds` rejects `lb = +Inf`, `ub = -Inf` and a constraint with no finite bound (all rows unbounded; a row unbounded beside a bounded one is accepted); the element type comes from the values when the input's is abstract (`Real[big"0.1"]` stays `BigFloat`).
- **Inputs (finding 22).** Callbacks must not be numbers, arrays, strings, symbols; components a vector or a tuple; names non-empty; kinds and labels accept strings (`constraint!`, the editing functions); fixed `t0`, `tf` promoted to one float type; `initial_time(ocp, v)`, `final_time(ocp, v)` reject a scalar `v` when `q > 1`.

## 2026-12-06 (P4: type-level data; findings 10, 11, 12, 19)

- **Interior time points (finding 10).** `TimeRegistry{P0,PF,I<:NamedTuple}`, interior points keyed by name; `interior_points` and `time_points` return tuples; `find_point(reg, s)` and `time_point(ocp, :τ)` are inferred for a constant symbol (the names `t0`, `tf` are reserved, so they are matched as literals). The setters rebuild the registry (`merge` keeps the position on replace, `structdiff` removes).
- **Dimensions in types (finding 11, D-B).** `StateArgument{N}`, `ControlArgument{M}`, `VariableArgument{Q}`, components `NTuple{N,String}`; `dimension` is a constant, and `Model` has the state type as a parameter. The consumer of the review (scalar argument when the dimension is 1) allocates nothing on 1.10 and 1.13. `components(a)` is now a tuple; the `*_components(ocp)` getters still return a fresh `Vector{String}`.
- **Block accessors (finding 12, D-D).** `lower_bounds`, `upper_bounds`, `row_labels`, `rows(b, label)`, `component_indices`, `block_function`, exported; `dimension(b) = length(lower_bounds(b))`. Defaults read the fields, so an extension block either has them or adds methods. Returned vectors are the block's own (no copy on a hot path), documented read-only.
- **Shared mutable state (finding 19).** Components immutable (tuples); `definition!(pre, ::Expr)` stores a deep copy.

## 2026-12-06 (P3: reading and writing a pre-model, extension arguments; findings 3, 4, 27, 9)

- **D-A undone (jb, 2026-12-06).** jb's answer to the review: names shared with other modellers (JuMP's `Model`, `name`, …) are not a concern: OCM starts from a blank page, does not track other modellers, and qualified names always resolve. Finding 9 is not a finding. `Model`, `AbstractModel`, `Issue`, `name`, `dimension`, `components`, `arguments` are exported again, as in PLAN §6 originally. Rejected: keep them public only.
- **Extension arguments (D-C).** Stored in the model as a `NamedTuple` type parameter (`extension_arguments(ocp)`, `argument(ocp, key)`), so `arguments(ocp)` infers. Parameter dependence by dispatch: `parameter_dependence(::AbstractArgument) = NoParameter()`, a parameter type returns `WithParameter()`; the model is `WithParameter` when one extension argument is. `is_time_dependent(a)` (default `false`; state and control `true`) drives the display (`x(t)`, `λ`). Public setters `argument!(pre, key, a; replace)` (checks of `state!`; base keys reserved) and `remove_argument!`.
- **Reading a pre-model.** Fields internal; getters with the names of the model getters, `nothing` when not declared (`time_point(pre, name)` too, where the model throws). New `dynamics_declaration` (pre-model and model) and `extension_arguments`. Writers of members given as objects: `dynamics!(pre, d::AbstractDynamics)`, `objective!(pre, criterion, terms::AbstractObjectiveTerm...)`.
- **Removal and copy.** `remove_control!`, `remove_variable!`, `remove_time_point!`, `copy(pre)` (no shared mutable state; callbacks shared). Tests read pre-models through the getters; the field writes left in the tests are deliberate (mutation checks, two kind types under one symbol).

## 2026-12-06 (P2: the kind interface; review findings 1, 2, 5, 6, 23, 26)

- **Keywords checked by core.** New interface method `accepted_keywords(kind)`; `constraint!` and `update_constraint!` reject other keywords with one `IncorrectArgument`, so `declare` receives only accepted ones (built-in `declare` methods lose `kw...` and their `f`/`rg`/`codim_f` rejections; `_no_other_keywords` and the `codim_f` special case of `Editing` are gone).
- **Generic `==`, `hash`, `copy` of declarations**, field by field (`isequal`, same type constructor; `copy` rebuilds with the default constructor, array fields copied). Core always calls `copy`. Two declarations with the same values in different element types are equal (as before for the built-in kinds). Rejected: keep per-type methods and document them as required (every extension would have to write them; the example got it wrong).
- **Defaults**: `requires = ()`, `kind_issues = Issue[]`; core checks requirements for every kind before `kind_issues` (the box `kind_issues` no longer does). `accepted_keywords`, `declare`, `declaration_keywords`, `assemble`, `empty_block` throw an `IncorrectArgument` naming the method when missing.
- **Display hooks in `Display`** (`show_math` moved from `Constraints`), with an explicit public names object `DisplayNames` (accessors `argument_name`, `component_names`, `path_arguments`, `endpoint_arguments`, `shape_arguments`) instead of IOContext keys; `show_math(io, kind, block, names)`, `term_text(term, names)`; new hooks `dynamics_text(d, names, n)`, `definition_text(d)`; fallbacks print the type name. `block_kind(block)` defaults to the field `kind`.
- **Rule 3**: partial `dynamics!` dispatches on the declared form (`PreconditionError` for an unknown form without `replace=true`); shapes printed by dispatch.
- **Kind symbols are global**: `constraint!` checks `kind_symbol(constraint_kind(s)) === s`; `validate` reports declarations of one symbol made with two kind types.

## 2026-12-06 (Fable review before v0.1.0: decisions, and the public API)

- **Review outcome.** 31 findings (report kept outside the repo, `~/OCM-reviews/fable-v010-report.md`): 14 that change the public API or the written interface of extensions, so to fix before registering; 17 that can come later. Core behaviour confirmed right (setters, `validate` gathering everything, box merging, round trip, `hash`, inference of the getters). Fixed in one PR per coherent group, each with its code review.
- Questions to jb, no answer after 15 minutes, recommended option taken in each:
  - **D-A, exports.** `Model`, `AbstractModel`, `Issue`, `name`, `dimension`, `components` and `arguments` are public and no longer exported: with JuMP loaded, `Model` and `name` are ambiguous, and removing an export after v0.1.0 is breaking while adding one is not. Rejected: keep PLAN §6 as it was and document the clash. PLAN §6 updated.
  - **D-B, dimensions in types.** The dimension goes in the type of the state, control and variable arguments, so that a consumer builds the callback arguments (scalar when the dimension is 1) type-stably. Rejected: run-time dimensions with a documented function barrier.
  - **D-C, extension arguments.** Stored as a `NamedTuple` type parameter of `Model`; parameter dependence derived by dispatch on the argument types; public `argument!`, `remove_argument!`, `argument`. Rejected: withdraw the parameter names from v0.1.
  - **D-D, blocks.** Accessors (`lower_bounds`, `upper_bounds`, `row_labels`, …), fields internal. Rejected: the six fields as API.
  - **D-E, scope.** Findings 1 to 23 and 26 to 31 before v0.1.0; 24 (`TestKit` on extension members), 25 (consumer contract) and 28 (transformation hook) after, being additive.
- **Public API (findings 7, 8, 13, 31.1).** One list: what a submodule exports is exported or public at top level (tested from Julia 1.11 on; `TestKit` excepted, reached as `OCM.TestKit`); `box_argument`, `constraint_range`, `known_kinds`, `argument` made public; `Constraints` no longer exports the build internals `assemble_constraints`, `constraints_issues`, `default_label`. Dead names removed: `ArgumentLayout`, `path_slots`, `endpoint_slots` (the model holds no layout; `arguments(ocp)` is the tuple of arguments), `Dimension`, `ctNumber` (a control-toolbox name). The type parameters of `Model` are declared not API. `LinearAlgebra` dropped (unused).
- **Batch jobs refused** (`QOSGrpCpuLimit`, the group CPU quota held by another job): test files run locally, full suites on CI.

## 2026-12-06 (one Fable review before registration)

- **A single independent Fable review, before v0.1.0, replaces the two milestone reviews** (end of phase 4 and end of phase 9, see `CLAUDE.md`). jb's suggestion, agreed: the phase-4 review targeted the stale branch `phase-4-constraints`, and its questions (kind interface, box merging, type stability, conventions) are folded into the phase-9 prompt, which reviews the whole package on `main` at `58a39cc`. Rejected: running both (overlapping findings, some on code that no longer exists).
- The review runs from a separate clone, outside this repo's Claude Code project, so that it does not load the development memory. Its findings are applied in one PR per coherent group, each with its code review, before asking jb's go for registration.
- Old pre-rebase backup branches `phase-3-setters` … `phase-8-testkit` deleted on the remote (jb's go).

## 2026-12-06 (merges of phases 3 to 10)

- PRs #3 to #10 merged into `main` (02:12 to 02:27), after code review, green CI (tests on 1.10 and the current release, JET, docs) and 15 minutes without an answer to the merge go. `main` CI green after the merges.
- **Stacked PRs: retarget before deleting.** Deleting the merged base branch of a stacked PR closes that PR on GitHub instead of retargeting it (it happened to #4; fixed by restoring the base branch at the same commit, reopening and retargeting). Rule kept for later stacks: retarget the next PR to `main` first, then delete the merged branch.
- Next: Fable reviews (end of phase 4, prompt sent; end of phase 9, prompt ready), then v0.1.0 registration on jb's explicit go.

## 2026-12-06 (phase 10 and its code review, PR #10)

- **Interface gaps found by writing the interior-point extension**, filled in core in a first commit: `time_point!` (the registry of PLAN §3.2 had no setter), `time_point`, `time_points`; `declaration_keywords` (see PR #6 review); `check_bounds` made public for the `declare` methods of extensions. PLAN §11 gets a note; spec § Times and § Setters updated, § Not in v0.1 item 2 narrowed to constraints and costs at interior points in the package itself.
- **The extension lives outside the package**, in `test/extensions/InteriorPointConstraints.jl`, loaded by the tests and included in the developer guide at docs build. Rejected: shipping it in `src/` (it would no longer show that an extension needs no edit of the package).
- Review: a fixed interior point must lie in ``[t_0, t_f]`` when both are fixed, and a free time point needs its own component of the variable (checked by `time_point!` and by `validate`); the issues on interior points suggest `time_point!`, not `time!`.
- `docs/src/developer.md` is generated from `docs/src-templates/developer.md` (gitignored), so its code is the tested file.

## 2026-12-06 (code review of PR #8, phase 8)

- `check_conventions` passes NaN-filled buffers as views (as `Stacked` does) and reports rows left unwritten; separate sample values for the initial and final states; a full dynamics is not checked twice.
- The checkers return issues instead of throwing (`build` or the round trip failing); `check_getters` compares with `isequal`, reports the error message, and only calls exported functions that are not builders or editing operations (plus `n_dynamics_parts`).
- **`Logging` (standard library) becomes a dependency** of the package, for `TestKit` to silence build warnings with the public API (it used `Base.CoreLogging`).

## 2026-12-06 (code review of PR #7, phase 7)

- **Display goes through dispatched methods**, as PLAN §2.2 asks (core code never lists the members of a family): `term_text(term, …)` for cost terms, `declaration_text(d)` for declarations in a pre-model, `declaration_kind(d)`; extension arguments appear in the displayed callback signatures and in box constraints on them.
- A label of a nonlinear block with several rows shows its rows in the stacked function, `c(…)[2:3]` (it showed `[2]`, read as a component). Partial dynamics in a pre-model show the rows still missing. Bounds print with `string` (no `1.0f0`).

## 2026-12-06 (code review of PR #6, phase 6)

- **Editing operations in their own submodule `OCM.Editing`** (after `Models`, since the operations on built models need `build`). Rejected: `PreModels` as in PLAN §8. `update_constraint!` also takes `rg` (boxes) and `codim_f`. `PLAN.md` §4 and §8 updated.
- **`declaration_keywords(d)`** added to the kind interface: `update_constraint!` reads the keywords of a declaration through it, so a kind added by an extension can be updated (the first version listed the two built-in declaration types).
- A one-sided bound left out of `update_constraint!` follows the new dimension (it kept its old length and made the update fail).
- Errors of an update name `update_constraint!(pre, :label)` as context.

## 2026-12-06 (code review of PR #5, phase 5)

- **`validate` lives in `OCM.Models`**, next to `build`, which runs the same checks (`build` = `validate` + assembly). Rejected: `PreModels` as in PLAN §8 (it would need the constraint checks, which come after it). `PLAN.md` §8 updated.
- **Test problems written in phase 5** (`TestKit`, problems only), because the exit criterion of phase 5 is the round trip on all test problems; the checkers are phase 8. As CLAUDE.md allows (phase 8 problems alongside earlier phases).
- **No shared mutable state** between a model and pre-models: declarations (with their bound vectors) are copied at `build` and `PreModel(ocp)`, and `constraint(ocp, label)` returns a copy. Blocks and argument objects returned by getters are documented as read-only (copying them at each call would allocate in hot paths).
- `constraint_block(ocp, kind)` with an unknown kind throws `IncorrectArgument` listing the known kinds; `arguments(ocp)` is documented as not type-stable once extension arguments exist.

## 2026-12-06 (code review of PR #4, phase 4)

- Bounds of declarations compared with `isequal` in `==`, so that `==` and `hash` agree (`-0.0` and `0.0`).
- The check of empty intersections keeps the precision of the bounds (it rounded to Float64, hiding an empty intersection of BigFloat bounds).
- An unknown keyword of `constraint!` throws `IncorrectArgument` (it was a raw `MethodError`).
- **`declaration_kind(d)`** added to the kind interface (default: the field `kind`), so that core code does not assume a field of an extension's declaration type. Rejected: documenting the field as required.
- `PLAN.md` §8: `Constraints` listed after `PreModels`.

## 2026-12-06 (code review of PR #3, phase 3)

- **Partial dynamics with `replace=true`** drops the full dynamics, the pieces that overlap the new range and the pieces outside `1:n`. Reason: after a state dimension shrinks, the stale pieces could otherwise not be removed (no remove operation, and `dynamics!` refused the overlap). Rejected: a separate `remove_dynamics!` setter (one more setter for a rare case). Spec rule 4 of § Setters updated.
- Extension functions of the dynamics forms and cost terms (`dynamics_parts`, `assemble_dynamics`, `dynamics_issues`, `find_term`, `has_term`, `terms`, …) declared `public`, as PLAN §6 asks.
## 2026-12-06 (phase 4)

### Constraints: kind interface made precise

- **D7. Three methods added to the kind interface of PLAN.md §3.5**: `kind_symbol(kind)` (inverse of `constraint_kind`, needed to key blocks and default labels), `kind_issues(kind, decls, pre)` (the inconsistencies of a kind, so that `build` and `validate` gather every problem before assembling, instead of `assemble` throwing at the first one), `empty_block(kind)` (getters of an absent kind return a block of dimension 0, D6). Rejected: checks inside `assemble` (one error at a time). `PLAN.md` §3.5 updated.
- **Submodule order:** `Constraints` comes after `PreModels` (its `declare` reads the pre-model, and it adds `constraint!`), not before it as in the §8 table. No change of content.
- **Box `rg`** may be any range of integers without repetition (step ranges allowed, as in the reference); the default (`nothing`, whole argument) is kept unresolved in the declaration and resolved at build, so a change of dimension with `replace=true` is followed.
- **Merging** happens at build (declarations stay separate in the pre-model, which keeps reopening lossless); the warning names the component and the labels.
- **No allocation** in stacked functions (`Stacked`, shared by partial dynamics and nonlinear blocks) needs `args::Vararg{Any,N}`: a plain `args...` passed through is not specialised and allocated 640 bytes per call.
- **Bound element type:** declarations keep the float of their own element type; a block promotes across its declarations (Float32 and BigFloat give BigFloat).

## 2026-12-06 (after PR #1)

- **PR #1 merged** (jb's go, 01:10). Phase 1 exit criterion (spec reviewed by jb) met.
- **GitHub Pages (jb):** the repo is made public after the first beta; until then the docs are previewed locally. Recipe (tested on compute73) in the header of `docs/make.jl`: `makedocs`, then `DocumenterVitepress.run_vitepress_command("docs/build", "preview")` (port 4173) or `dev_docs` (port 5173), with an SSH tunnel from the laptop.

## 2026-12-06 (phases 1 to 3)

### Phase 1: decisions made while writing the specification

Taken without asking (small, reversible, recorded in `docs/src/spec.md` § Decisions):

- **D3. `finalize` → `assemble`.** The kind-interface method that merges the declarations of a kind at build is named `assemble`, not `finalize`: `Base.finalize` exists, and a same-named unexported function would confuse readers and tools. Rejected: keep `finalize`. `PLAN.md` §3.5 updated.
- **D4. Setter order.** A setter requires another one only when it needs a dimension to check its input (partial dynamics needs `state!`, box constraints need their argument, a free time needs `variable!`). The reference implementation (CTModels) also requires state and times before the objective and the constraints; this is not needed since `build` checks global consistency. Rejected: copying the reference order rules.
- **D5. Default labels.** `Symbol(kind, "_", k)` with the smallest free `k`, deterministic, so that reopening and rebuilding gives the same labels. Rejected: `gensym`-like labels (the reference), which break the round trip.
- **D6. Getters of an absent control or variable** return `0`, `""`, `String[]` instead of throwing, so a consumer reads every model the same way. Rejected: throwing a `PreconditionError`.
- **Equality of models** compares declarations, functions by identity (`===`); derived objects (assembled dynamics, stacked constraints) are not compared, since they are rebuilt closures. Needed for `build(PreModel(ocp)) == ocp`.
- **Generic rebuild** on built models: `rebuild(f, ocp)` (reopen, apply `f`, build), on top of `add_constraint`, `remove_constraint`, `update_constraint`. Rejected name: `edit` (clashes with `InteractiveUtils.edit`, loaded in the REPL).
- **Names of time points** (`t0`, `tf`) are outside the namespace of distinct names, so that a variable named `tf` (common for a free final time) is allowed. Rejected: including them in the check.
- **Abstract definitions:** `EmptyDefinition` (default) and `ExpressionDefinition` wrapping an `Expr`; `definition!(pre, ex::Expr)` wraps.
- **CI** is self-contained (`julia-actions`), not the `control-toolbox/CTActions` reusable workflows used by OptimalControl.jl: those need the CT registry and organisation secrets (`SSH_KEY`), and a repo-secret setup is jb's call. Docs deploy to `gh-pages` with `GITHUB_TOKEN`; serving the site (GitHub Pages on a private repo) is a repository setting left to jb.
- **Docs skeleton** copies `docs/src/.vitepress` (config, theme, MathJax plugin, Julia REPL transformer) and the `VersionPicker` and `SidebarDrawerToggle` components from OptimalControl.jl; the OptimalControl-specific parts (model inspector, example gallery, author badges, Literate, InterLinks, API-reference manager from CTBase) are left out.

### Phase 1: questions to jb (answered)

- **D1. Name of the submodule `OCM.Base` of PLAN.md §8.** A submodule named `Base` shadows Julia's `Base` inside the package. Options: 1. `OCM.Basics` (recommended); 2. `OCM.Common`; 3. keep `OCM.Base`. **Answer (jb, 2026-12-06 00:55): 1, `OCM.Basics`.** `PLAN.md` §8 updated.
- **D2. `time_dependence!`.** Options: 1. required before `build`, as in the reference API, no silent default (recommended); 2. optional, default autonomous; 3. optional, default non-autonomous. **Answer (jb): 1, required.**

### Session start, state of the repo

- `main` holds `PLAN.md`, `CLAUDE.md`, `README.md`, `LICENSE` (commit d16a516); uncommitted edits to `PLAN.md` and `CLAUDE.md` introduce this file; they are committed in the phase-1 PR.
- No package code, docs or CI yet. Phase 0 done (plan approved, repo created by jb). The repo is private.
- Tooling: Julia 1.10.13 and 1.13.4 (juliaup), no system Node (DocumenterVitepress brings its own through `NodeJS_jll`).
