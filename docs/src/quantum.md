# Quantum models

This page is the specification of quantum models: closed quantum systems on a product of
sites, with a Hamiltonian that is a sum of local terms. A quantum model is a `quModel`, built
from the same `PreModel` as a `Model`. What is not said here is as in the
[specification](spec.md) and in the [abstract syntax](abstract.md).

The names that this page adds are in the submodule `OptimalControlModels.Quantum`, loaded with the
package. It exports those of the user, such as `quModel`, `quantum_state!` or `spin_matrices`;
the others, such as `InputCostTerm` and `SchrodingerDynamics`, are reached as
`OptimalControlModels.Quantum.InputCostTerm`.

```julia
using OptimalControlModels
using OptimalControlModels.Quantum

ω, A, B, Ω, T = 0.3, 1.2, 0.4, 1.0, 4.0
CNOT = [1 0 0 0; 0 1 0 0; 0 0 0 1; 0 0 1 0]

qu = @def begin
    t ∈ [0, T], time
    U ∈ L(C² ⊗ C²), state
    u ∈ R², control
    (X, Y, Z) = spin_matrices, operators
    H = ω*Z₂ + A*Z₁*Z₂ + B*Z₁*X₂ + u₁(t)*X₁ + u₂(t)*Y₁
    U(0) == I
    U̇(t) == -im * H * U(t)
    u₁(t)^2 + u₂(t)^2 ≤ Ω^2, disk
    gate_infidelity(U(T), CNOT) → min
end
```

## Problem class

The sites ``1, \dots, p`` have dimensions ``d_1, \dots, d_p``, and the space is
``\mathbf{C}^{d_1} \otimes \cdots \otimes \mathbf{C}^{d_p}``, of dimension
``n = \prod_a d_a``. The state ``q(t)`` is a complex matrix with ``n`` rows and ``k``
columns, or a vector of length ``n``. It follows the Schrödinger equation, with
``\hbar = 1``,

```math
q'(t) = -i\,H\bigl(t, u(t), v\bigr)\,q(t), \qquad q(t_0) = E, \qquad
H(t, u, v) = \sum_{j=1}^{K} a_j(t, u, v)\,P_j,
```

where each coefficient ``a_j`` is real and each ``P_j`` is a Hermitian matrix on a few sites,
tensored with the identity on the others. The full matrix of ``H`` is never formed. The cost
to minimise or maximise is

```math
g\bigl(E, q(t_f), v\bigr) + \int_{t_0}^{t_f} \Bigl(f^0\bigl(t, q(t), u(t), v\bigr)
+ \ell\bigl(t, u(t), v\bigr)\Bigr)\,\mathrm{d}t,
```

with at least one of the three terms, and the constraints are

```math
\begin{aligned}
c_l &\le c\bigl(t, u(t), v\bigr) \le c_u, & h_l &\le h(v) \le h_u, \\
d_l &\le d\bigl(q(\tau), v\bigr) \le d_u, & b_l &\le b\bigl(t, q(t), u(t), v\bigr) \le b_u,
\end{aligned}
```

with ``\tau`` the final time or an interior time point, boundary constraints on
``(q(t_0), q(t_f), v)``, and boxes on the control and on the variable. The state, or some of its
entries, can be fixed at ``\tau``: ``q(\tau) = \varphi``, a strict target. Times, control, variable and their conventions are those of a `Model`; the control
and the variable are real.

## Conventions

1. **Order of the basis.** That of `kron(A₁, …, A_p)`: the site 1 is the slowest index.
2. **Operators.** `spin_matrices(d)` gives ``X, Y, Z`` for the spin ``(d-1)/2``, Hermitian,
   with trace 0 and ``[X, Y] = iZ``. Hence ``-iX, -iY, -iZ`` are in ``\mathfrak{su}(d)``. For
   a qubit, they are the Pauli matrices divided by 2. This is the only convention.
3. **Levels.** The levels of a site are counted from 0, as in ``|01\rangle``. For a spin, the
   level 0 has the largest eigenvalue of ``Z``.
4. **Callbacks.** The shapes are the following; an absent control or variable is `nothing`,
   and an argument of dimension 1 is a scalar, except the state, which is always an array.

| Function | Signature | Value |
| :--- | :--- | :--- |
| coefficient ``a_j`` | `a(t, u, v)` | a real number |
| Mayer cost ``g`` | `g(q0, qf, v)` | a real number |
| integral cost ``f^0`` | `f0(t, q, u, v)` | a real number |
| integral cost ``\ell`` | `l(t, u, v)` | a real number |
| `:input` constraint ``c`` | `c!(val, t, u, v)` | writes into `val` |
| `:static` constraint ``h`` | `h!(val, v)` | writes into `val` |
| `:point` constraint ``d`` | `d!(val, q, v)` | writes into `val` |
| `:path` constraint ``b`` | `b!(val, t, q, u, v)` | writes into `val` |
| `:boundary` constraint | `b!(val, q0, qf, v)` | writes into `val` |

5. **Extension arguments** come after `v` in every callback, only when declared: with a
   parameter ``\lambda``, `a(t, u, v, λ)`, `h!(val, v, λ)`, and so on. The matrices of the
   terms never depend on them.

## Functional API

```julia
using LinearAlgebra: I, kron
X, Y, Z = spin_matrices(2)
pre = PreModel()
time!(pre; t0=0, tf=T)
quantum_state!(pre, [2, 2], :propagator, "U")
control!(pre, 2)
initial_state!(pre, I)
hamiltonian_term!(pre, 2, Z, ω)
hamiltonian_term!(pre, (1, 2), kron(Z, Z), A)
hamiltonian_term!(pre, (1, 2), kron(Z, X), B)
hamiltonian_term!(
    pre, 1, X, (t, u, v) -> u[1]; uses=:control, label=:drive_x,
)
hamiltonian_term!(
    pre, 1, Y, (t, u, v) -> u[2]; uses=:control, label=:drive_y,
)
constraint!(pre, :input; f=(c, t, u, v) -> (c[1] = u[1]^2 + u[2]^2; nothing),
            ub=Ω^2, label=:disk)
objective!(pre, :min; mayer=GateInfidelity(CNOT))
time_dependence!(pre; autonomous=true)
qu = build(pre)
```

### Setters

| Setter | Declares | Requires first |
| :--- | :--- | :--- |
| `quantum_state!(pre, dims, shape, name="q", components; count, replace)` | the sites and the state | none |
| `initial_state!(pre, E; replace)` | the initial value | `quantum_state!` |
| `remove_initial_state!(pre)` | removes the initial value | the initial value |
| `operator!(pre, name, source; replace)` | a name for an operator, used by the abstract syntax | `quantum_state!` |
| `operator!(pre, names, source; replace)` | several names, for as many matrices or a function that returns them | `quantum_state!` |
| `hamiltonian_term!(pre, sites, matrix, a; uses, label, replace)` | one term | `quantum_state!` |
| `hamiltonian_term!(pre, P, a; uses, label, replace)` | the terms of a local operator `P` | `quantum_state!` |
| `update_hamiltonian_term!(pre, label; matrix, sites, coefficient, uses)` | changes a term, or those of a local operator | the term |
| `remove_hamiltonian_term!(pre, label)` | removes a term, or those of a local operator | the term |
| `remove_operator!(pre, name)` | removes a name | the operator |

1. **State.** `shape` is `:propagator` (``q`` is ``n \times n``), `:state` (a vector of length
   ``n``) or an integer ``k \ge 1`` (``n \times k``, also for ``k = 1``), which is also written
   `:states` with `count=k`, so that `state_shape(qu)` and `state_count(qu)` can be given back.
   `state!` and
   `quantum_state!` declare the same part of the pre-model: the second call is an error
   without `replace=true`. With the shape `:state`, the entries have names, by default `q₁`, …,
   `qₙ`, in the order of the basis: for two qubits, `q₁` is the amplitude on ``|00\rangle`` and
   `q₂` on ``|01\rangle``.
2. **Initial value.** A matrix or vector with the size of the state, whose columns have norm
   1 to rounding; they need not be orthogonal. `I` is accepted for a propagator. Without
   `initial_state!`, the initial value of a propagator is the identity; that of the other
   shapes is required.
3. **Operators.** `source` is a matrix, or a function of the dimension of a site.
   `operator!(pre, (:X, :Y, :Z), spin_matrices)` declares three names, as does a tuple of three
   matrices. A name contains no
   digit, and is distinct from the other names of the problem.
4. **Terms.** `sites` is an integer, or distinct integers in any order, the matrix being in the
   order `kron(site, site, …)`. It is stored with the sites sorted. It must be Hermitian to
   rounding, ``\lVert M - M^*\rVert \le 100\,\varepsilon\,\lVert M\rVert``, and is stored as
   ``(M + M^*)/2``. In `update_hamiltonian_term!`, `sites` gives the order of the new matrix
   in the same way; it is required when the term acts on several sites. There is no limit on the number of sites.
5. **Coefficients.** `a` is a real number or a function. `uses` is a symbol or a collection of
   symbols among `:time`, `:control`, `:variable` and the keys of the extension arguments. A
   number uses nothing. Without `uses`, a function is taken to use every argument of the
   problem, and the time only if the problem is not autonomous. This is resolved by `build`.
   This default is always right, but then `is_drift` is false for a function that does not use
   the control: `uses` gives a more precise description, which the packages that read the model
   can exploit. It must not omit an argument. `TestKit.check_conventions` changes those that are
   not in `uses`, and reports the ones that change the value at a few points; it can miss a
   dependence.
6. **Labels of terms** are unique among the terms, and independent of those of the
   constraints. The default is `:term_k`, as for the constraints.
7. **Terms of a local operator.** One term for each set of sites, all with the coefficient `a`.
   A part that is zero to rounding is dropped (at most ``10\,\varepsilon`` times the largest
   part, in norm). A multiple of the identity is added to the first other part;
   alone, it is an error, since it only changes the global phase. Each part must be Hermitian.
   With several parts, the label `l` gives `l_1`, `l_2`, …. The label `l` stands for all of
   them: `hamiltonian_term(qu, l)` is the vector of these terms, `update_hamiltonian_term!`
   changes their coefficient or what it uses (a new matrix is an error, since each has its own),
   and `remove_hamiltonian_term!` removes them. No other term can take this label. A term
   `l_1` replaced by one term is still one of them.

### Functionals

| Object | Value ``F(q)``, with ``k`` columns |
| :--- | :--- |
| `GateInfidelity(V; phase=:free)` | ``1 - \lvert\mathrm{Tr}(V^* q)\rvert^2/k^2`` |
| `GateInfidelity(V; phase=:fixed)` | ``1 - \mathrm{Re}\,\mathrm{Tr}(V^* q)/k`` |
| `TransferInfidelity(Φ)` | ``1 - \frac{1}{k}\sum_c \lvert\langle\varphi_c, q_c\rangle\rvert^2`` |
| `Expectation(P)` | ``\frac{1}{k}\sum_c \langle q_c, P\,q_c\rangle`` |

`V` and `Φ` have the size of the state, with columns of norm 1, and `P` is a Hermitian matrix
of size ``n`` or a local operator. A functional is called as `F(q)`, and is also a Mayer
function, `F(q0, qf, v, …) = F(qf)`, and the function of a `:point` constraint. A consumer
recognises it by its type. The functions `gate_infidelity(q, V; phase)`,
`transfer_infidelity(q, Φ)` and `expectation(q, P)` give the same values. `expectation(q, P)` checks
at each call that `P` is Hermitian; `Expectation(P)` checks it once.

### Cost

`objective!(pre, criterion; mayer, lagrange, input)`: `input` is the integral cost
``\ell(t, u, v)``, stored in an `InputCostTerm`. It is separate from `lagrange` because it does
not contain the state.

### Constraints

| Kind | Form | Keywords |
| :--- | :--- | :--- |
| `:control`, `:variable` | boxes, as for a `Model` | `rg`, `lb`, `ub` |
| `:input` | ``l \le c(t, u, v) \le u`` | `f`, `lb`, `ub`, `codim_f` |
| `:static` | ``l \le h(v) \le u`` | `f`, `lb`, `ub`, `codim_f` |
| `:point` | ``l \le d(q(\tau), v) \le u`` | `time` (default `"tf"`), `f`, `lb`, `ub`, `codim_f` |
| `:point`, strict target | ``q_{rg}(\tau) = \varphi`` | `time` (default `"tf"`), `rg` (default: the whole state), `equals` |
| `:path` | ``l \le b(t, q, u, v) \le u`` | `f`, `lb`, `ub`, `codim_f` |
| `:boundary` | ``l \le b(q_0, q_f, v) \le u`` | `f`, `lb`, `ub`, `codim_f` |

1. `time` is the name of a time point: `"tf"`, or one declared with `time_point!`, fixed or
   free. The initial time is refused, since the initial state is known; so is, by `build`, a fixed
   time point with the same value.
2. **Strict target.** `constraint!(pre, :point; equals=φ)` imposes ``q(t_f) = \varphi``, global
   phase included, and `rg` restricts it to some entries: rows for a vector, `(rows, columns)`
   for a matrix. Each complex equality is two real rows: the real parts of all the entries
   first, then the imaginary parts. The function of the constraint is an object,
   `StateEntries(rg)`, so that a consumer can recognise a target. A target up to a phase is
   `TransferInfidelity(φ)` equal to 0. Since the columns of the state have norm 1, so have those
   of a target on the whole state, and the norm is at most 1 on some entries. `I` is accepted for a
   square state; as an argument of an infidelity, it needs `using LinearAlgebra`. The model does not say otherwise whether a target can be reached.
3. `:state` boxes are refused, since complex numbers are not ordered: bound `abs2` of an entry,
   with `:path`.
4. **Functions of a block.** `block_function(constraint_block(qu, kind))` writes all the rows of
   a kind `:input`, `:static`, `:path` or `:boundary`. For `:point`, each constraint has its own
   instant, hence its own function: with `block = constraint_block(qu, :point)`,
   `block_function(block, label)` is `d!(val, q, v)`, which writes the rows
   `rows(block, label)`, at the time point `constraint(qu, label).time`.
5. `:input`, `:static`, `:point` and `InputCostTerm` need a quantum state. They could be opened
   to the problems of `Model` later.

### Build

`build(pre)` returns a `quModel` when the state is a quantum one, and a `Model` otherwise. The
checks are those of a `Model`, with the following ones:

1. the dynamics has at least one term; a dynamics given by `dynamics!` is refused with a
   quantum state, and terms, operators or an initial state with a real one;
2. the sites of each term exist, and its matrix has the size of these sites (they may have
   changed since);
3. the initial value and the functionals have the size of the state;
4. `uses` names arguments of the problem, and not `:time` when the problem is declared
   autonomous;
5. the time point of each `:point` constraint exists;
6. each operator given by a matrix fits at least one set of sites;
7. there is a variable when there is a `:static` constraint, and a control or a variable when
   there is an `:input` one, unless the problem has extension arguments.

### Getters

The getters of a `Model` on times, control, variable, objective, constraints, traits and
definition apply. `state_components(qu)` gives the names of the entries of a vector, and is
empty for a matrix. The getters of the kind `:state` answer that there is none: an empty block,
and the dimension 0. `dynamics_parts` does not apply, and throws a `PreconditionError`.

| Getter | Result |
| :--- | :--- |
| `site_dimensions(qu)`, `site_count(qu)` | ``(d_1, \dots, d_p)`` (a vector), ``p`` |
| `state_dimension(qu)` | ``n`` |
| `state_count(qu)` | ``k`` (1 for a vector) |
| `state_shape(qu)` | `:propagator`, `:state` or `:states` |
| `initial_state(qu)` | ``E``, with the size of the state |
| `hamiltonian_terms(qu)` | the terms, in order |
| `hamiltonian_term(qu, label)` | one term (a vector for the label of several terms) |
| `hamiltonian_coefficients(qu)` | `a!(a, t, u, v)`, which writes the ``K`` coefficients |
| `locality(qu)` | the largest number of sites of a term |
| `operators(qu)` | the names declared, with their sources |
| `input_cost(qu)`, `has_input_cost(qu)` | ``\ell`` |
| `dynamics(qu)` | `f!(dq, t, q, u, v)`, which writes ``-iHq`` |
| `hamiltonian_matrix(qu, t, u, v)` | the full matrix, for tests and small cases |

A term has the fields `sites`, `matrix`, `coefficient`, `uses` and `label`, and two predicates:

- `is_drift(term)`: it does not use the control;
- `is_constant(term)`: it uses neither the control nor the time.

`hamiltonian_coefficients(qu)` and `dynamics(qu)` do not allocate by themselves, and can be called from several threads.
`dynamics(qu)` is for checks.

### Editing

`PreModel(qu)`, `rebuild`, `add_constraint`, `update_constraint`, `remove_constraint` and
`map_functions` work as for a `Model`, with `build(PreModel(qu)) == qu`. `map_functions`
applies to the coefficients that are functions, and leaves the numbers and the functionals
unchanged. `copy(pre)` shares no mutable state.

### For consumers

`check_supported(qu)`, with its default keywords, refuses a quantum model. A consumer says what
it handles:

```julia
using OptimalControlModels: MayerTerm
using OptimalControlModels.Quantum: InputCostTerm, SchrodingerDynamics

check_supported(
    qu;
    dynamics=(SchrodingerDynamics,),
    terms=(MayerTerm, InputCostTerm),
    kinds=(:control, :variable, :input, :static, :point),
)
```

It checks the rest with the getters, for instance `locality(qu) ≤ 2` or `is_autonomous(qu)`.

### Solutions

A [`Solution`](spec.md#Solutions) of a quantum model has a state and a costate that are
complex arrays of the size of the state, ``(n)`` or ``(n, k)``; on ``N`` times, or sampled on
``N`` nodes, they have size ``(n, N)`` or ``(n, k, N)``. The multipliers of `:input` are
functions of the time, those of `:static` and `:point` are vectors. The conventions are those
of the specification for a [complex state](spec.md#Multipliers). The initial value is a datum
of the problem, hence there is no condition on ``p(t_0)``. Without an integral cost nor a path
constraint on the state, the costate follows the equation of the state,

```math
p'(t) = -i\,H\bigl(t, u(t), v\bigr)\,p(t).
```

The test problem `spin_flip` has an exact solution, which `TestKit.check_solution` checks:

```@example qusol
using OptimalControlModels, OptimalControlModels.Quantum
using OptimalControlModels.TestKit: check_solution
using OptimalControlModels.Quantum.QuantumTestKit: exact_solution

sol = exact_solution(:spin_flip)
```

```@example qusol
state(sol)(1.0), costate(sol)(1.0), size(state(sol)([0.0, 0.5, 1.0]))
```

```@example qusol
check_solution(sol; grid=range(0, 1; length=11))
```

## Abstract syntax

### Declarations

| Statement | Meaning |
| :--- | :--- |
| `U ∈ L(C² ⊗ C²), state` | `quantum_state!(pre, [2, 2], :propagator, "U")` |
| `ψ ∈ C³ ⊗ C², state` | `quantum_state!(pre, [3, 2], :state, "ψ")` |
| `ψ = (a, b) ∈ C², state` | the same as for a vector, with names for the entries |
| `Q ∈ (C³ ⊗ C³)^4, state` | `quantum_state!(pre, [3, 3], 4, "Q")` |
| `U ∈ L(C^d), state` | the same, `d` being a vector of dimensions, as `C^fill(2, p)` |
| `(X, Y, Z) = spin_matrices, operators` | `operator!(pre, (:X, :Y, :Z), spin_matrices)` |
| `a = ladder_matrix, operator` | `operator!(pre, :a, ladder_matrix)` |
| `W = M, operator` | `operator!(pre, :W, M)`, for a matrix `M` of the user |
| `U(0) == I`, `ψ(0) == e` | `initial_state!` |
| `U̇(t) == -im * H * U(t)`, `im * U̇(t) == H * U(t)` | one `hamiltonian_term!` per term of `H` |

1. **Sets.** `C` is ``\mathbf{C}``, of dimension 1; `C²`, `C^2` and `ℂ²` are the same set. In
   `C^d`, an integer `d` is *one* site of dimension `d`, and a vector gives one site per entry.
   See the examples below.
2. **Operators.** `operator` and `operators` are the same word: they say that the names on the
   left are operators, to be placed on sites. What stands between `=` and this word is a value of
   the user: a matrix, or a function of the dimension of a site, such as `spin_matrices`, given
   without its argument. With several names, it is a tuple of as many matrices,
   `(X, Y, Z) = (σx, σy, σz), operators`, or a function that returns them.
3. **Sizes.** The declaration of an operator has no size. The function is called with the
   dimension of the site where the operator is used: on `C³ ⊗ C²`, `Z₁` is a spin 1 and `Z₂` a
   spin 1/2.
4. **Initial value.** In this statement, `I` is the identity (`$I` is a value of the user). The
   statement has no label.
5. `replace` can follow these statements, as for the others. `a, remove` removes an operator.
   `U̇(t) == …, replace` replaces all the terms. When one name of a declaration such as
   `(X, Y, Z) = …` is replaced or removed, `expression(qu)` loses the whole declaration.
   The terms hold the matrices of the operators: an update that replaces or removes an operator of
   the Hamiltonian must also write the equation again, with `replace`. This is checked as long as the terms are those
   of the equation: after a change of the terms with the setters, they are no longer linked to it.
6. **Number type.** In a block, `spin_matrices` and `ladder_matrix` give `Float64` matrices. For
   another type, write for instance `X = spin_matrices(BigFloat, 3)[1], operator`.

The sites are part of the problem, and not only the dimension ``n``: `C^4` and `C² ⊗ C²` have
the same vectors, but the operators are not the same.

| Sites and state | Abstract syntax | Functional API | Operators |
| :--- | :--- | :--- | :--- |
| one site of dimension 4 (spin 3/2) | `ψ ∈ C^4, state` | `quantum_state!(pre, [4], :state, "ψ")` | `Z₁`, 4 × 4 |
| two qubits | `ψ ∈ C² ⊗ C², state` or `ψ ∈ C^[2, 2], state` | `quantum_state!(pre, [2, 2], :state, "ψ")` | `Z₁`, `Z₂`, 2 × 2 each |
| a spin 1 and two qubits | `ψ ∈ C³ ⊗ C² ⊗ C², state` or `ψ ∈ C^[3, 2, 2], state` | `quantum_state!(pre, [3, 2, 2], :state, "ψ")` | `Z₁` is 3 × 3, `Z₂` and `Z₃` are 2 × 2 |
| `p` qubits | `ψ ∈ C^fill(2, p), state` | `quantum_state!(pre, fill(2, p), :state, "ψ")` | `Z[a]` for `a` in `1:p` |
| four states of one qubit | `Q ∈ (C²)^4, state` | `quantum_state!(pre, [2], 4, "Q")` | `Z₁`, 2 × 2 |
| propagator of two qubits | `U ∈ L(C² ⊗ C²), state` or `U ∈ L(C^[2, 2]), state` | `quantum_state!(pre, [2, 2], :propagator, "U")` | `Z₁`, `Z₂`, 2 × 2 each |

A transfer from ``|00\rangle`` to ``|11\rangle`` with a strict target, in both forms:

```julia
e, φ = basis_state([2, 2], (0, 0)), basis_state([2, 2], (1, 1))

qu = @def begin
    t ∈ [0, T], time
    ψ ∈ C^[2, 2], state
    u ∈ R², control
    (X, Y, Z) = spin_matrices, operators
    ψ(0) == e
    ψ̇(t) == -im * (A*Z₁*Z₂ + u₁(t)*X₁ + u₂(t)*X₂) * ψ(t)
    ψ(T) == φ, target
    ∫(u₁(t)^2 + u₂(t)^2) → min
end
```

```julia
X, Y, Z = spin_matrices(2)
pre = PreModel()
time!(pre; t0=0, tf=T)
quantum_state!(pre, [2, 2], :state, "ψ")
control!(pre, 2)
initial_state!(pre, e)
hamiltonian_term!(pre, (1, 2), kron(Z, Z), A)
hamiltonian_term!(pre, 1, X, (t, u, v) -> u[1]; uses=:control)
hamiltonian_term!(pre, 2, X, (t, u, v) -> u[2]; uses=:control)
constraint!(pre, :point; equals=φ, label=:target)
objective!(pre, :min; input=(t, u, v) -> u[1]^2 + u[2]^2)
time_dependence!(pre; autonomous=true)
qu = build(pre)
```

### Entries of the state

As for a real state: `ψ₁(t)`, `ψ1(t)`, `ψ[1](t)`, `ψ[1:2](T)` and `ψ(t)[1]` for a vector, and
`U[1, 2](T)`, `Q[:, 1](T)` and `U(T)[1, 2]` for a matrix, which has no names such as `U₁₂`. The
indices are those of the basis, from 1. The names of a vector are recognised when they are
read, so that they cost nothing for a large ``n``.

### Operators on sites

`Z[a]` is the operator `Z` on the site `a`, an integer or an expression of the indices of a
sum. `Z₁` and `Z1` are `Z[1]`, for the sites of the problem, without a limit at 9: `Z₁₂` is
the site 12. When `Z1` is also the name of a value defined outside the block, it is an error:
write `Z₁` or `Z[1]` for the operator, and `$Z1` for the value. `Z₁` is always the operator. A matrix on two sites is placed with `W[a, b]`, in the order
`kron(site a, site b)`.

The product of operators is written with `*`: `Z₁*X₂`, `Z[a]*Z[a+1]`. A joined name such as
`Z₁X₂` is an error.

### Hamiltonian

`H` is an expression, most often an alias. It is a sum of summands; a summand is a product of
real factors, which may contain `t`, `u(t)` and the variable, and of factors made of
operators, which may not.

```julia
H = ∑(J*Z[a]*Z[a+1] for a in 1:p-1) + ∑(u[a](t)*X[a] for a in 1:p)
H = ∑(J[a, b]*Z[a]*Z[b] for a in 1:p for b in a+1:p)
H = ∑(J*(X[a]*X[b] + Y[a]*Y[b]) for (a, b) in bonds) + cos(w*t)*u(t)*X₁
```

1. **Terms.** A summand gives one term for each of its sets of sites, with the rules of
   `hamiltonian_term!(pre, P, a)`. So `J*X₁*X₂ + J*Y₁*Y₂` gives two terms, and
   `J*(X₁*X₂ + Y₁*Y₂)` one term. The Hamiltonian is the same.
2. **Parentheses.** A factor made only of operators and constants is one matrix. A factor that
   also contains the control, the variable or the time is expanded:
   `(u₁(t)*X₁ + u₂(t)*Y₁)*Z₂` gives two terms.
3. **Order.** The order of the factors is kept on one site (`X₁*Y₁`), and does not matter
   between sites.
4. **Constants.** A real constant goes into the coefficient, and a complex one into the matrix:
   `u(t)*im*(a₁' - a₁)`. A summand whose constant is zero gives no term, unless they all are.
5. **Hermitian.** Each term must be Hermitian, with one exception: the summands with a constant
   coefficient are added together on each set of sites when one of them is not Hermitian, so
   that `J*a₁'*a₂ + J*a₁*a₂'` is accepted. With a control, write `u(t)*(a₁ + a₁')`.
6. **Sums.** `sum` and `∑` of a generator, with one or several `for`, and `if`. The ranges
   do not depend on the problem. Summands that repeat are compiled once in a sum, and one by one
   when they are written out.
7. **Uses.** `uses` is read from the names in the coefficient.
8. **When values are read.** The matrices, the constants without names of the problem and the
   ranges are read when the block is run; the factors with a name of the problem, when the
   functions are called. So `ω*Z₁ + cos(ω*t)*X₁` reads `ω` at both moments; `$ω` is its value
   when the block is run. A global that is not `const` also makes the functions allocate, as in
   the [abstract syntax](abstract.md).
9. **Form of the equation.** The right-hand side is a product whose first factor is `-im`, whose
   last factor is the state at `t`, and whose other factors make the Hamiltonian. A sum such as
   `-im*H₀*U(t) - im*H₁*U(t)` is refused: write `-im*(H₀ + H₁)*U(t)`. The first factor is checked by its value: `-im/ħ` is
   accepted when `ħ` is 1; otherwise, write `-im*(H/ħ)*U(t)`.

### Costs and constraints

| Formula | Read as |
| :--- | :--- |
| `gate_infidelity(U(T), V) → min` | Mayer, `GateInfidelity(V)`; also `transfer_infidelity`, `expectation` |
| another formula in `U(T)` | Mayer, a function |
| `∫(u₁(t)^2) → min` | `input` |
| `∫(expectation(ψ(t), P)) → min` | `lagrange` |
| `gate_infidelity(U(T), V) ≤ ε` | `:point` at the final time |
| `expectation(ψ(5), P) ≤ 0.1` | `:point` at an interior time |
| `expectation(ψ(T), Z₁*Z₂) → min` | Mayer, `Expectation` of a local operator |
| `u₁(t)^2 + u₂(t)^2 ≤ 1` | `:input` |
| `v₁^2 + v₂ ≤ 1` | `:static` |
| `v₁*t ≤ 1` | `:input`: a constraint on the variable for all times |
| `expectation(ψ(t), P) ≤ 0.1` | `:path` |
| `ψ(T) == φ`, `ψ₁(T) == 0`, `U(T) == V` | strict target, `:point` with `equals` |
| `abs2(ψ₁(t)) ≤ 0.1` | `:path` |
| `abs2(ψ(0)' * ψ(T)) ≥ 0.9` | `:boundary`: it contains the initial state and the final one |
| `-1 ≤ u₁(t) ≤ 1` | box |

1. **Functionals.** A call to one of the three functions is read as an object when it is the
   whole expression, its first argument is the state at one instant, and its other arguments do
   not contain names of the problem. Its other arguments are then read when the block is run.
   With a factor, or a target that depends on the variable, it is a function.
2. **Operators in `expectation`.** Its second argument is a matrix of the size of the state, or an
   expression of the operators of the block, with the rules of the Hamiltonian:
   `expectation(ψ(T), ∑(Z[a]*Z[a+1] for a in 1:p-1))`. The full matrix is not formed. This holds
   anywhere in a formula, as in `1 - 2expectation(ψ(T), Z₁)`. The operator has constants only: a
   factor with a name of the problem stands before `expectation`, and a sum over the sites inside it.
   The operator, or the matrix, is read and checked once, when the block is run.
3. **Interior times.** A number, or a component of the variable, different from the initial and
   final times. The time point is declared if it does not exist, and removed by the next block when
   no constraint uses it. A constraint has one instant.
4. **Initial time.** A constraint that contains only the initial state, as `abs2(ψ₂(0)) ≤ 0.5`, is
   constant, and is an error. With the variable or the final state, it is of kind `:boundary`.
5. **Integrals.** If one integrand contains the state, all the integrals go to `lagrange`.
6. **Equalities.** An equality on the state or its entries may be complex, also at an interior
   time. The other expressions constrained, and the costs, are real: write `real(…)` and
   `imag(…)` for both parts. The functions throw an error on a complex value.

### Errors

| Statement | Message |
| :--- | :--- |
| `Z₁Z₂` | the product of operators is written with `*`: `Z₁*Z₂` |
| `Z₃`, with two sites | there is no site 3: the problem has 2 sites |
| `u₁(t)*a₁` | the matrix on site 1 is not Hermitian; write `u₁(t)*(a₁ + a₁')` |
| `exp(u₁(t)*Z₁)` | not a sum of products of a real coefficient and operators |
| `Z₁ + u₁(t)` | the summand `u₁(t)` has no operator |
| `J/2Z₁*Z₂` | Julia reads `J/(2Z₁)*Z₂`: division by an operator; write `J/2*Z₁*Z₂` |
| `W[1, 2]` | the matrix is 4 × 4, and the sites (1, 2) have dimensions (3, 2), hence 6 × 6 |
| `U̇(t) == H * U(t)` | the factor `-im` of the Schrödinger equation is missing |
| `H * ψ(t)` in a cost | operators stand in the Hamiltonian, or in the second argument of `expectation` |
| `expectation(ψ(T), v*Z₁)` | the operator contains `v`, which is not constant; write `v*expectation(ψ(T), Z₁)` |
| `abs2(ψ₂(0)) ≤ 0.5` | constant: the state is known at the initial time |
| `ψ₁(t) ≤ 0.1` | an entry of the state is complex, and has no order; write `abs2(ψ₁(t)) ≤ 0.1` |
| `ψ₁(0) == 1` | the initial state is given as a whole: `ψ(0) == e` |
| `spin_matrices` for one name | 1 name is given for 3 matrices |
| `(X, Y) = spin_matrices(2), operators` | 2 names are given for 3 matrices |
| `n1*Z₁`, with an operator `n` and a value `n1` | `n1` is the operator `n` on the site 1, and also a value defined outside the block |
| `X = M, operator, replace` alone in an update | the Hamiltonian is written with the operator `X`; write the equation again (likewise for a cost or a constraint) |
| `ψ(T) == [1, 1]` | the target has norm 1.414…; divide it by its norm |
| `X₁`, with `X` not declared | `X₁` is not defined; if `X` is an operator, declare it: `X = …, operator` |

`2E1` and `2f1` are numbers for Julia (20.0), which cannot be detected: write `2*E1` or `2E₁`.

### Definition and updates

The statements are kept, displayed and updated as for a `Model`. `expression(qu)` contains the
declarations of the operators, and can be given to `@def`. The names of the operators are part
of the model, so an update can use them without a new declaration. The aliases are not: `H`
has to be written again.

## Display

```text
Quantum optimal control problem (autonomous)
  time       t ∈ [t0, tf], t0 = 0.0, tf = 4.0
  state      U(t) ∈ L(C² ⊗ C²)
  control    u(t) ∈ R², components u₁, u₂
  initial    U(t0) = identity
  operators  X, Y, Z
  objective  minimise gate infidelity of U(tf)
  dynamics   dU/dt = -i H U, with 5 terms in H (3 drift)
      :term_1  0.3 on site 2
      :term_2  1.2 on sites (1, 2)
      :term_3  0.4 on sites (1, 2)
      :term_4  u₁(t) on site 1
      :term_5  u₂(t) on site 1
  constraints
    input (1 row)
      :disk  u₁(t)^2 + u₂(t)^2 ≤ 1.0
```

The exact text is fixed by the snapshots of the tests. Above 12 terms, the list is cut.

## Not in the first version

| Extension | What is ready |
| :--- | :--- |
| parameter ``\lambda`` in the syntax (`λ ∈ R, parameter`), `fix_parameter` | all the signatures; to be added for `Model` and `quModel` together |
| free initial state | the initial value is an object of a type of its own (`FixedInitialState`) |
| open systems | another form of dynamics, and another state |
| penalty on the variation of the control | needs a real state next to the quantum one; to be designed |
| long products of operators on many sites | another storage of the matrix of a term, behind the same getters |

Explicit time, integral costs and any number of sites per term are in the first version.
