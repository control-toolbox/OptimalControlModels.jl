module TestQuantumRecords

using Test, LinearAlgebra
using OptimalControlModels
using OptimalControlModels.Quantum
const OCM = OptimalControlModels

plain(x) = sprint(show, MIME"text/plain"(), x)

const ω, A, B, Ω, T = 0.3, 1.2, 0.4, 1.0, 4.0
const CNOT = [1 0 0 0; 0 1 0 0; 0 0 0 1; 0 0 1 0]
const K = 0.7
twice(d) = 2 .* spin_matrices(d)

two_spins() = @def begin
    t ∈ [0, T], time
    U ∈ L(C² ⊗ C²), state
    u ∈ R², control
    (X, Y, Z) = spin_matrices, operators
    H = ω * Z₂ + A * Z₁ * Z₂ + B * Z₁ * X₂ + u₁(t) * X₁ + 2u₂(t) * Y₁
    U̇(t) == -im * H * U(t)
    u₁(t)^2 + u₂(t)^2 ≤ Ω^2, disk
    gate_infidelity(U(T), CNOT) + ∫(0.1 * u₁(t)^2) → min
end

# what `expression` gives, read again, defines the same problem
function reads_again(q, t=0.1, u=[0.2, 0.3], v=nothing)
    OCM.has_complete_definition(q) || return false
    r = Core.eval(@__MODULE__, :(@def $(expression(q))))
    return Base.invokelatest(same, q, r, t, u, v)
end
function same(q, r, t, u, v)
    x = initial_state(q)
    # the order can change: the declarations are applied first
    return Set(expression(q).args) == Set(expression(r).args) &&
           hamiltonian_matrix(q, t, u, v) == hamiltonian_matrix(r, t, u, v) &&
           length(hamiltonian_terms(q)) == length(hamiltonian_terms(r)) &&
           operators(q) == operators(r) &&
           x == initial_state(r) &&
           collect(keys(constraints(q))) == collect(keys(constraints(r))) &&
           has_mayer_cost(q) == has_mayer_cost(r) &&
           (!has_mayer_cost(q) || mayer(q)(x, x, v) == mayer(r)(x, x, v)) &&
           has_input_cost(q) == has_input_cost(r) &&
           (!has_input_cost(q) || input_cost(q)(t, u, v) == input_cost(r)(t, u, v)) &&
           plain(q) == plain(r)
end

@testset "expression, read again" begin
    q = two_spins()
    @test reads_again(q)
    @test reads_again(@update q U̇(t) == -im * (K * Z₁ * Z₂ + u₁(t) * X₂) * U(t), replace)
    @test reads_again(@update q a = ladder_matrix, operator)
    @test reads_again(@update q disk, remove)
    @test reads_again(@update q ∫(u₁(t)^2) → min, replace)
    @test reads_again(@update q U(0) == CNOT)
    @test reads_again(@update q abs2(U[1, 1](2)) ≤ 0.5, mid)
    chain = @def begin
        v ∈ R, variable
        t ∈ [0, v], time
        ψ ∈ C^[2, 2, 2], state
        u ∈ R², control
        (X, Y, Z) = spin_matrices, operators
        ψ(0) == basis_state([2, 2, 2], [0, 0, 1])
        ψ̇(t) == -im * (∑(Z[a] * Z[a + 1] for a in 1:2) + u₁(t) * X₁) * ψ(t)
        v ≥ 0.1
        v → min
    end
    @test reads_again(chain, 0.1, [0.2, 0.3], 1.0)
end

@testset "updates of operators, sites and times" begin
    q = two_spins()
    complete = OCM.has_complete_definition
    H(q) = hamiltonian_matrix(q, 0.1, [0.2, 0.3], nothing)
    # the operators are names of the model, the aliases are not
    r = @update q U̇(t) == -im * (K * Z₁ * Z₂) * U(t), replace
    Z = spin_matrices(2)[3]
    @test H(r) ≈ K * kron(Z, Z)
    # the terms hold the matrices: the equation is written again in the same block
    @test_throws "is written with the operator" @update q begin
        (X, Y, Z) = twice, operators, replace
    end
    r = @update q begin
        (X, Y, Z) = twice, operators, replace
        U̇(t) == -im * (K * Z₁ * Z₂) * U(t), replace
    end
    @test H(r) ≈ 4K * kron(Z, Z) && reads_again(r)
    # a removed operator
    @test_throws "is written with the operator `Y`" @update q Y, remove
    r = rebuild(p -> remove_operator!(p, :Y), q)
    @test H(r) == H(q) && !haskey(operators(r), :Y) && !complete(r)
    # other sites, with what depends on them
    @test_throws InconsistentModel @update q U ∈ L(C² ⊗ C³), state, replace
    r = @update q begin
        U ∈ L(C² ⊗ C³), state, replace
        U̇(t) == -im * (Z₁ * Z₂ + u₁(t) * X₁) * U(t), replace
        ∫(u₁(t)^2) → min, replace
    end
    @test site_dimensions(r) == [2, 3] && reads_again(r)
    # a term changed by hand is not in the statements
    pre = PreModel(q)
    update_hamiltonian_term!(pre, :term_1; coefficient=3.0)
    @test !complete(build(pre))
    # the model given is not changed
    @test reads_again(q)
end

@testset "display" begin
    q = two_spins()
    @test plain(q) == """
    Quantum optimal control problem (autonomous)
      time       t ∈ [t0, tf], t0 = 0.0, tf = 4.0
      state      U(t) ∈ L(C² ⊗ C²)
      control    u(t) ∈ R², components u₁, u₂
      initial    U(t0) = identity
      operators  X, Y, Z
      objective  minimise gate infidelity of U(tf) + ∫ 0.1 * u₁(t)^2 dt
      dynamics   dU/dt = -i H U, with 5 terms in H (3 drift)
          :term_1  0.3 on site 2
          :term_2  1.2 on sites (1, 2)
          :term_3  0.4 on sites (1, 2)
          :term_4  u₁(t) on site 1
          :term_5  2.0 * u₂(t) on site 1
      constraints
        input (1 row)
          :disk  u₁(t)^2 + u₂(t)^2 ≤ 1.0"""
    # by hand: the function has no text
    pre = PreModel()
    time!(pre; t0=0, tf=1)
    quantum_state!(pre, [2], :state, "ψ")
    @test !occursin("initial ", plain(pre)) && !occursin("operators", plain(pre))
    control!(pre, 1)
    initial_state!(pre, [0, 1])
    hamiltonian_term!(pre, 1, [0 1; 1 0], (t, u, v) -> u; uses=:control, label=:drive)
    s = plain(pre)
    @test occursin("\n  initial    ψ(t0) = basis vector 2 of 2\n", s)
    @test occursin("\n      :drive  a(u(t)) on site 1", s)
    initial_state!(pre, [1, im] / sqrt(2); replace=true)
    @test occursin("\n  initial    ψ(t0) fixed\n", plain(pre))
    # what does not fit the state
    quantum_state!(pre, [3], :state, "ψ"; replace=true)
    @test occursin("ψ(t0) does not fit the state", plain(pre))
    # what a function uses
    pre = PreModel(q)
    hamiltonian_term!(pre, 1, [1 0; 0 -1], (t, u, v) -> cos(t); uses=:time, label=:d)
    @test occursin(":d       a(t) on site 1", plain(pre))
    # products of sums, and indices of sums
    q = @def begin
        t ∈ [0, 1], time
        U ∈ L(C² ⊗ C²), state
        u ∈ R⁴, control
        (X, Y, Z) = spin_matrices, operators
        H₁ = 2 * (u₁(t) + u₂(t)) * X₁ + cos(t) * (u₁(t) - 1) * X₂ + X₁ / (1 + u₁(t)^2)
        H₂ = ∑(u[2a - 1](t) * Y[a] + (1 + sin(t + a)) * Z[a] for a in 1:2)
        U̇(t) == -im * (H₁ + H₂) * U(t)
        ∫(u₁(t)^2) → min
    end
    texts(q) = [m[1] for m in eachmatch(r":term_\d+ +(.*) on site", plain(q))]
    @test texts(q) == [
        "2.0 * (u₁(t) + u₂(t))",
        "cos(t) * (u₁(t) - 1)",
        "1 / (1 + u₁(t)^2)",
        "u[1](t)",
        "1 + sin(t + 1)",
        "u[3](t)",
        "1 + sin(t + 2)",
    ]
    # the names have changed: no formula with the former ones
    pre = PreModel(q)
    control!(pre, 4, "w"; replace=true)
    @test texts(build(pre)) ==
        ["a(w(t))", "a(t, w(t))", "a(w(t))", "a(w(t))", "a(t)", "a(w(t))", "a(t)"]
    # the list of terms is cut above 12
    function chain(n)
        pre = PreModel()
        quantum_state!(pre, [2], :propagator)
        for k in 1:n
            hamiltonian_term!(pre, 1, [0 1; 1 0], k)
        end
        return plain(pre)
    end
    @test count(":term_", chain(12)) == 12 && !occursin("more", chain(12))
    @test count(":term_", chain(13)) == 11 && occursin("\n      … and 2 more", chain(13))
end

end # module
