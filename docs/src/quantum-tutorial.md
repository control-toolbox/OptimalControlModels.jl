# Tutorial on quantum models

This page writes three problems: a gate on two spins, a transfer between the levels of one
system, and a chain of spins. The rules are on the page [Quantum models](quantum.md).

## A gate on two spins

Two coupled spins are driven by a control that acts on the first one. The state is the
propagator ``U(t)``, a matrix of size ``4 \times 4`` that starts from the identity, and the goal
is the gate CNOT at the time ``T``.

```@example quantum
using OptimalControlModels
using OptimalControlModels.Quantum

ω, A, B, T = 0.3, 1.2, 0.4, 4.0
CNOT = [1 0 0 0; 0 1 0 0; 0 0 0 1; 0 0 1 0]

gate = @def begin
    t ∈ [0, T], time
    U ∈ L(C² ⊗ C²), state
    u ∈ R², control
    (X, Y, Z) = spin_matrices, operators
    H = ω*Z₂ + A*Z₁*Z₂ + B*Z₁*X₂ + u₁(t)*X₁ + u₂(t)*Y₁
    U̇(t) == -im * H * U(t)
    u₁(t)^2 + u₂(t)^2 ≤ 1, disk
    gate_infidelity(U(T), CNOT) → min
end
```

The second spin has no control of its own: the coupling `B*Z₁*X₂` is what moves it. `Z₂` is the
operator `Z` on the site 2. Products of operators are written with `*`. The
Hamiltonian is kept as a list of terms, each with its sites, its matrix and its coefficient:

```@example quantum
hamiltonian_terms(gate)
```

```@example quantum
h = hamiltonian_term(gate, :term_2)
h.sites, h.coefficient, is_drift(h)
```

The coefficients are computed together, in place, for a time, a control and a variable (here
`nothing`):

```@example quantum
a = zeros(length(hamiltonian_terms(gate)))
hamiltonian_coefficients(gate)(a, 0.0, [0.5, -0.5], nothing)
a
```

For a small system, the whole matrix helps to check what was written:

```@example quantum
hamiltonian_matrix(gate, 0.0, [0.5, -0.5], nothing)
```

## A transfer in free time

The state is now a vector, so its initial value is given. The final time is free: it is the
variable. It is bounded above, since a slower transfer always costs less. The population of the intermediate level is bounded at one instant, and the cost has an
integral that does not read the state.

```@example quantum
e = basis_states([3], [[0], [1], [2]])
C₁ = [0 1 0; 1 0 0; 0 0 0]
C₂ = [0 0 0; 0 0 1; 0 1 0]

transfer = @def begin
    tf ∈ R, variable
    t ∈ [0, tf], time
    ψ ∈ C³, state
    u ∈ R², control
    K = C₁, operator
    L = C₂, operator
    ψ(0) == e[:, 1]
    ψ̇(t) == -im * (u₁(t)*K₁ + u₂(t)*L₁) * ψ(t)
    1 ≤ tf ≤ 10
    -1 ≤ u₁(t) ≤ 1
    -1 ≤ u₂(t) ≤ 1
    abs2(ψ₂(0.5)) ≤ 0.5, middle
    transfer_infidelity(ψ(tf), e[:, 3]) +
        ∫(0.1 * (u₁(t)^2 + u₂(t)^2)) → min
end
```

The entries of the state are complex, so a bound is on `abs2(ψ₂(0.5))`, not on `ψ₂(0.5)`. A strict
target is an equality at the final time. It replaces the infidelity in the cost:

```@example quantum
strict = @update transfer begin
    ψ₁(tf) == 0, first
    ψ₂(tf) == 0, second
    ∫(u₁(t)^2 + u₂(t)^2) → min, replace
end
constraint_labels(strict)
```

## A chain of spins

Sums over the sites are written with `∑`, or `sum`. The number of sites is a value of the user:

```@example quantum
chain(p) = @def begin
    t ∈ [0, 1], time
    ψ ∈ C^fill(2, p), state
    u ∈ R^p, control
    (X, Y, Z) = spin_matrices, operators
    bonds = ∑(X[a]*X[a+1] + Y[a]*Y[a+1] + Z[a]*Z[a+1] for a in 1:p-1)
    ψ(0) == basis_state(fill(2, p), zeros(Int, p))
    ψ̇(t) == -im * (bonds + ∑(u[a](t)*X[a] for a in 1:p)) * ψ(t)
    transfer_infidelity(ψ(1), basis_state(fill(2, p), ones(Int, p))) → min
end

chain(3)
```

Each summand gives its own terms. The products on the same bond can be one term, with a matrix
declared as an operator on two sites:

```@example quantum
Sx, Sy, Sz = spin_matrices(2)
heisenberg = kron(Sx, Sx) + kron(Sy, Sy) + kron(Sz, Sz)

shorter(p) = @def begin
    t ∈ [0, 1], time
    ψ ∈ C^fill(2, p), state
    u ∈ R^p, control
    X = Sx, operator
    W = heisenberg, operator
    ψ(0) == basis_state(fill(2, p), zeros(Int, p))
    ψ̇(t) == -im * (∑(W[a, a+1] for a in 1:p-1) +
                   ∑(u[a](t)*X[a] for a in 1:p)) * ψ(t)
    transfer_infidelity(ψ(1), basis_state(fill(2, p), ones(Int, p))) → min
end

u = [0.1, 0.2, 0.3]
H₁ = hamiltonian_matrix(chain(3), 0.0, u, nothing)
H₂ = hamiltonian_matrix(shorter(3), 0.0, u, nothing)
length(hamiltonian_terms(chain(3))),
length(hamiltonian_terms(shorter(3))), H₁ ≈ H₂
```

## With the functional API

The same setters as for a `Model` declare the times, the control, the cost and the constraints.
Those of the quantum part are `quantum_state!`, `initial_state!` and `hamiltonian_term!`. The
keyword `uses` says what a coefficient reads. It is optional: without it, a function is taken to
read everything.

```@example quantum
pre = PreModel()
time!(pre; t0=0, tf=1)
quantum_state!(pre, [2], :state, "ψ")
control!(pre, 1)
initial_state!(pre, [1, 0])
hamiltonian_term!(pre, 1, Sz, 0.3; label=:drift)
hamiltonian_term!(pre, 1, Sx, (t, u, v) -> u; uses=:control, label=:drive)
constraint!(pre, :control; lb=-1, ub=1)
objective!(
    pre, :min;
    mayer=TransferInfidelity([0, 1]), input=(t, u, v) -> 0.1u^2,
)
time_dependence!(pre; autonomous=true)
qubit = build(pre)
```

`TestKit.check_conventions` calls the functions of a quantum model too. An empty vector means
that nothing was found.

```@example quantum
OptimalControlModels.TestKit.check_conventions(qubit)
```
