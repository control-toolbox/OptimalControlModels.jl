module TestQuantumAbstract

using OptimalControlModels
using OptimalControlModels.Quantum
using LinearAlgebra: LinearAlgebra, diagm, kron, norm
using Test
# the helpers of runtests.jl, which runs this file
using Main: allocs, reasons
const OCM = OptimalControlModels

function thrown(f)
    return try
        f()
        nothing
    catch e
        e
    end
end
issues(e::ParsingError) = e.issues
issues(e) = [e]
squeezed(s) = replace(s, " " => "")
# whether one error is thrown, whose reason and suggestion contain these texts, spaces aside
function says(f, texts...)
    e = thrown(f)
    (e isa OCMException && length(issues(e)) == 1) || return false
    i = only(issues(e))
    all_text = squeezed(string(i.reason, " ", i.suggestion))
    return all(t -> occursin(squeezed(t), all_text), texts)
end

function coefs(qu, args...)
    return (
        a=zeros(length(hamiltonian_terms(qu))); hamiltonian_coefficients(qu)(a, args...); a
    )
end

# the same terms, the coefficients being compared at a point
function same_terms(p, q, args...)
    a, b = hamiltonian_terms(p), hamiltonian_terms(q)
    return length(a) == length(b) &&
           all(
               x.sites == y.sites && x.matrix ≈ y.matrix && x.uses == y.uses for
               (x, y) in zip(a, b)
           ) &&
           coefs(p, args...) ≈ coefs(q, args...)
end
value(qu, label, args...) = vcat(constraint_function(qu, label)(args...))

const ω, A, B, Ω, T = 0.3, 1.2, 0.4, 1.0, 4.0
const CNOT = [1 0 0 0; 0 1 0 0; 0 0 0 1; 0 0 1 0]

# The coefficient of a term is the product of its factors, written as a recursion on a
# tuple (`Hamiltonians._times`): it stays inferred and allocation-free with many factors.
@testset "coefficients with many factors" begin
    qu = @def begin
        t ∈ [0, 1], time
        ψ ∈ C², state
        u ∈ R², control
        (X, Y, Z) = spin_matrices, operators
        H =
            Z₁ +
            u₁(t) *
            u₂(t) *
            u₁(t) *
            u₂(t) *
            u₁(t) *
            u₂(t) *
            u₁(t) *
            u₂(t) *
            u₁(t) *
            u₂(t) *
            u₁(t) *
            u₂(t) *
            X₁
        ψ(0) == [1, 0]
        ψ̇(t) == -im * H * ψ(t)
        ∫(u₁(t)^2) → min
    end
    c = hamiltonian_coefficients(qu)
    a, u = zeros(2), [0.9, 1.1]
    @inferred c(a, 0.0, u, nothing)
    @test a ≈ [1.0, (0.9 * 1.1)^6] || a ≈ [(0.9 * 1.1)^6, 1.0]
    @test allocs(c, a, 0.0, u, nothing) == 0
end

@testset "the example of the page, in both forms" begin
    qu = @def begin
        t ∈ [0, T], time
        U ∈ L(C² ⊗ C²), state
        u ∈ R², control
        (X, Y, Z) = spin_matrices, operators
        H = ω * Z₂ + A * Z₁ * Z₂ + B * Z₁ * X₂ + u₁(t) * X₁ + u₂(t) * Y₁
        U(0) == I
        U̇(t) == -im * H * U(t)
        u₁(t)^2 + u₂(t)^2 ≤ Ω^2, disk
        gate_infidelity(U(T), CNOT) → min
    end
    X, Y, Z = spin_matrices(2)
    pre = PreModel()
    time!(pre; t0=0, tf=T)
    quantum_state!(pre, [2, 2], :propagator, "U")
    control!(pre, 2)
    initial_state!(pre, LinearAlgebra.I)
    hamiltonian_term!(pre, 2, Z, ω)
    hamiltonian_term!(pre, (1, 2), kron(Z, Z), A)
    hamiltonian_term!(pre, (1, 2), kron(Z, X), B)
    hamiltonian_term!(pre, 1, X, (t, u, v) -> u[1]; uses=:control, label=:drive_x)
    hamiltonian_term!(pre, 1, Y, (t, u, v) -> u[2]; uses=:control, label=:drive_y)
    constraint!(
        pre, :input; f=(c, t, u, v) -> (c[1]=u[1]^2 + u[2]^2; nothing), ub=Ω^2, label=:disk
    )
    objective!(pre, :min; mayer=GateInfidelity(CNOT))
    time_dependence!(pre; autonomous=true)
    qf = build(pre)
    u = [0.3, 0.7]
    @test qu isa quModel && is_autonomous(qu)
    @test same_terms(qu, qf, 0.0, u, nothing)
    @test objective(qu) == objective(qf)
    @test state(qu) == state(qf) && initial_state(qu) == initial_state(qf)
    @test OCM.declaration_kind(constraint(qu, :disk)) == OCM.Quantum.InputConstraint()
    @test value(qu, :disk, 0.0, u, nothing) == value(qf, :disk, 0.0, u, nothing)
    @test count(is_drift, hamiltonian_terms(qu)) == 3
    @test allocs(hamiltonian_coefficients(qu), zeros(5), 0.0, u, nothing) == 0
    q = initial_state(qu)
    @test allocs(dynamics(qu), similar(q), 0.0, q, u, nothing) == 0
    @test build(PreModel(qu)) == qu
    @test collect(keys(operators(qu))) == [:X, :Y, :Z]
end

@testset "state transfer, in both forms" begin
    e, φ = basis_state([2, 2], (0, 0)), basis_state([2, 2], (1, 1))
    qu = @def begin
        t ∈ [0, T], time
        ψ ∈ C^[2, 2], state
        u ∈ R², control
        (X, Y, Z) = spin_matrices, operators
        ψ(0) == e
        ψ̇(t) == -im * (A * Z₁ * Z₂ + u₁(t) * X₁ + u₂(t) * X₂) * ψ(t)
        ψ(T) == φ, target
        ∫(u₁(t)^2 + u₂(t)^2) → min
    end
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
    qf = build(pre)
    @test same_terms(qu, qf, 0.0, [0.3, 0.7], nothing)
    @test constraint(qu, :target) == constraint(qf, :target)
    @test has_input_cost(qu) && !has_lagrange_cost(qu) && !has_mayer_cost(qu)
    @test input_cost(qu)(0.0, [1.0, 2.0], nothing) == 5
    @test initial_state(qu) == e
end

@testset "sets" begin
    d, p = [3, 2], 3
    function declared(f)
        pre = PreModel()
        f(pre)
        return site_dimensions(pre), state_shape(pre), state_count(pre)
    end
    @test declared(p -> @update! p U ∈ L(C² ⊗ C^3), state) == ([2, 3], :propagator, 6)
    @test declared(p -> @update! p U ∈ L(ℂ²), state) == ([2], :propagator, 2)
    @test declared(p -> @update! p ψ ∈ C³ ⊗ C² ⊗ C², state) == ([3, 2, 2], :state, 1)
    @test declared(q -> @update! q ψ ∈ C^d, state) == ([3, 2], :state, 1)
    @test declared(q -> @update! q ψ ∈ C^fill(2, p), state) == ([2, 2, 2], :state, 1)
    @test declared(q -> @update! q ψ ∈ C^p, state) == ([3], :state, 1)
    @test declared(q -> @update! q ψ ∈ C^4, state) == ([4], :state, 1)
    @test declared(q -> @update! q ψ ∈ C² ⊗ C^d, state) == ([2, 3, 2], :state, 1)
    @test declared(q -> @update! q ψ ∈ C, state) == ([1], :state, 1)
    @test declared(q -> @update! q Q ∈ (C³ ⊗ C³)^4, state) == ([3, 3], :states, 4)
    @test declared(q -> @update! q Q ∈ (C²)^1, state) == ([2], :states, 1)
    @test declared(q -> @update! q Q ∈ (C^d)^p, state) == ([3, 2], :states, 3)
    pre = PreModel()
    @update! pre ψ = (a, b) ∈ C², state
    @test components(pre.state) == ["a", "b"]
    @test says(() -> @update!(pre, (ψ ∈ C³, state)), "already declared", "replace")
    @update! pre ψ ∈ C³, state, replace
    @test site_dimensions(pre) == [3]
    @test says(() -> @update!(PreModel(), (u ∈ C², control)), "the control is real")
    @test says(
        () -> @update!(PreModel(), (ψ ∈ C² ⊗ R², state)), "not understood", "C² ⊗ C²"
    )
    @test says(() -> @update!(PreModel(), (ψ ∈ C^1.5, state)), "1.5")
    @test says(() -> @update!(PreModel(), U=((a, b) ∈ L(C²), state)), "entries of a matrix")
end

# a problem on these sites, with the Hamiltonian of the statements
macro terms(dims, h)
    w = occursin("W[", string(h)) ? :(W = (M, operator)) : :(W = 0)
    return esc(quote
        @def begin
            v ∈ R², variable
            t ∈ [0, 1], time
            U ∈ L(C^$dims), state
            u ∈ R³, control
            (X, Y, Z) = spin_matrices, operators
            a = ladder_matrix, operator
            $w
            U̇(t) == -im * $h * U(t)
            ∫(u₁(t)^2) → min
        end
    end)
end
const M = kron(spin_matrices(2)[3], spin_matrices(2)[1])
const uᵗ, vᵗ = [0.3, 0.7, -0.2], [0.9, 0.4]
full(qu) = hamiltonian_matrix(qu, 0.5, uᵗ, vᵗ)

@testset "Hamiltonians" begin
    X, Y, Z = spin_matrices(2)
    a = ladder_matrix(2)
    E = [1 0; 0 1]
    J, K, p = 0.6, [0.1, 0.2, 0.3], 3
    on1(P) = kron(P, E)
    on2(P) = kron(E, P)
    number(qu) = length(hamiltonian_terms(qu))
    # names of the sites
    q = @terms [2, 2] (J * Z₁ * X₂ + J * Z1 * X2 + J * Z[1] * X[2] + J * X[2] * Z[1])
    @test number(q) == 4 && full(q) ≈ 4J * kron(Z, X)
    @test all(
        h -> h == hamiltonian_terms(q)[1].matrix, [h.matrix for h in hamiltonian_terms(q)]
    )
    # one term for each summand and set of sites
    @test number(@terms [2, 2] (J * X₁ * X₂ + J * Y₁ * Y₂)) == 2
    @test number(@terms [2, 2] (J * (X₁ * X₂ + Y₁ * Y₂))) == 1
    q = @terms [2, 2] (J * (X₁ + Y₂))
    @test [h.sites for h in hamiltonian_terms(q)] == [[1], [2]] && full(q) ≈ J * (on1(X) + on2(Y))
    # signs and nested sums
    q = @terms [2, 2] (-J * X₁ - (J * Y₁ - Z₂) + (-(X₂ + J * Y₂)))
    @test number(q) == 5
    @test full(q) ≈ -J * on1(X) - J * on1(Y) + on2(Z) - on2(X) - J * on2(Y)
    @test full(@terms [2, 2] (-X₁ * X₂)) ≈ -kron(X, X)
    # parentheses with the control are expanded
    q = @terms [2, 2] ((u₁(t) * X₁ + u₂(t) * Y₁) * Z₂)
    @test number(q) == 2 && full(q) ≈ 0.3kron(X, Z) + 0.7kron(Y, Z)
    q = @terms [2, 2] ((1 + u₁(t) * X₁) * Z₂)
    @test number(q) == 2 && full(q) ≈ on2(Z) + 0.3kron(X, Z)
    # the order on one site is kept
    @test full(@terms [2] (im * (X₁ * Y₁ - Y₁ * X₁))) ≈ -Z
    @test full(@terms [3] (Z₁^2 + (X₁ + Y₁)^2)) ≈
        (S=spin_matrices(3); S[3]^2 + (S[1] + S[2])^2)
    # sizes: a spin 1 and a spin 1/2; a matrix on two sites, in both orders
    S = spin_matrices(3)
    @test full(@terms [3, 2, 2] (Z₁ * Z₂)) ≈ kron(S[3], Z, E)
    @test full(@terms [2, 2] W[1, 2]) ≈ kron(Z, X)
    @test full(@terms [2, 2] W[2, 1]) ≈ kron(X, Z)
    # real factors
    q = @terms [2] (J * cos(2t) * u₁(t) / (2J + v₂) * X₁)
    @test full(q) ≈ J * cos(1.0) * 0.3 / (2J + 0.4) * X
    @test only(hamiltonian_terms(q)).uses == Set([:time, :control, :variable])
    @test !is_autonomous(q)
    q = @terms [2] ((v₁ + u[2](t)) * Z₁ + v[2] * X₁ + K[2] * Y₁ + (v₁^2 - v₂) * X₁)
    @test number(q) == 4 && full(q) ≈ 1.6Z + 0.4X + 0.2Y + (0.81 - 0.4) * X
    @test map(is_drift, hamiltonian_terms(q)) == [false, true, true, true]
    @test is_autonomous(q)
    # constants: complex ones are in the matrix
    q = @terms [2] (u₁(t) * im * (a₁' - a₁) / 2)
    @test full(q) ≈ 0.3im * (a' - a) / 2
    @test hamiltonian_terms(q)[1].matrix ≈ im * (a' - a)
    @test full(@terms [2] (2X₁ * (1 + 0im))) ≈ 2X
    # a multiple of the identity
    @test full(@terms [2, 2] (J * (1 - Z₁) / 2)) ≈ J * (one(zeros(4, 4)) - on1(Z)) / 2
    # Hermitian sums of constant summands
    q = @terms [2, 2] (J * a₁' * a₂ + u₁(t) * X₁ + J * a₁ * a₂')
    @test number(q) == 2 && full(q) ≈ J * (kron(a', a) + kron(a, a')) + 0.3on1(X)
    @test hamiltonian_terms(q)[1].coefficient == J
    q = @terms [2] (2a₁ + X₁ + a₁' + a₁')
    @test number(q) == 1 && full(q) ≈ 2a + 2a' + X
    @test full(@terms [2, 2] (a₁'a₂ + (a₁'a₂)')) ≈ kron(a', a) + kron(a, a')
end

@testset "sums" begin
    X, Y, Z = spin_matrices(2)
    p, J, bonds = 3, [0.1 0.2 0.3; 0.4 0.5 0.6; 0.7 0.8 0.9], [(1, 2), (3, 1)]
    at(P, k) = kron((i == k ? P : [1 0; 0 1] for i in 1:p)...)
    d = fill(2, p)
    q = @terms d (∑(Z[b] * Z[b + 1] for b in 1:(p - 1)) + sum(u[b](t) * X[b] for b in 1:p))
    @test [h.sites for h in hamiltonian_terms(q)] == [[1, 2], [2, 3], [1], [2], [3]]
    @test full(q) ≈
        sum(at(Z, b) * at(Z, b + 1) for b in 1:2) + sum(uᵗ[b] * at(X, b) for b in 1:3)
    @test length(hamiltonian_coefficients(q).groups) == 2           # one type for the controls
    @test allocs(hamiltonian_coefficients(q), zeros(5), 0.0, uᵗ, vᵗ) == 0
    H = sum(J[b, c] * at(Z, b) * at(Z, c) for b in 1:p for c in (b + 1):p)
    @test full(@terms d ∑(J[b, c] * Z[b] * Z[c] for b in 1:p for c in (b + 1):p)) ≈ H
    @test full(@terms d ∑(J[b, c] * Z[b] * Z[c] for b in 1:p, c in 1:p if b < c)) ≈ H
    @test full(@terms d ∑(∑(J[b, c] * Z[b] * Z[c] for c in (b + 1):p) for b in 1:p)) ≈ H
    q = @terms d ∑(u₂(t) * (X[b] * X[c] + Y[b] * Y[c]) for (b, c) in bonds)
    @test full(q) ≈ 0.7sum(at(X, b) * at(X, c) + at(Y, b) * at(Y, c) for (b, c) in bonds)
    @test [h.sites for h in hamiltonian_terms(q)] == [[1, 2], [1, 3]]
    # a sum as a factor, with and without operators
    @test full(@terms d (u₁(t) * ∑(X[b] for b in 1:p))) ≈ 0.3sum(at(X, b) for b in 1:p)
    @test full(@terms d (∑(v[b] * u[b](t) for b in 1:2) * X₁)) ≈ (0.27 + 0.28) * at(X, 1)
    # an empty sum adds nothing
    @test length(hamiltonian_terms(@terms d (X₁ + ∑(Z[b] for b in 1:0)))) == 1
    @test length(hamiltonian_terms(@terms d (X₁ + 2∑(Z[b] for b in 1:0)))) == 1
    # sites above 9
    n = 12
    q = @def begin
        t ∈ [0, 1], time
        ψ ∈ C^fill(2, n), state
        Z = (d -> spin_matrices(d)[3]), operator
        ψ(0) == basis_state(fill(2, n), zeros(Int, n))
        ψ̇(t) == -im * (Z₁₂ + Z11 * Z₂) * ψ(t)
        abs2(ψ₄₀₉₆(1)) → max
    end
    @test [h.sites for h in hamiltonian_terms(q)] == [[12], [2, 11]]
end

@testset "values read when the block is run" begin
    g = Ref(2.0)
    c(x) = g[] * x
    q = @terms [2] (g[] * X₁ + c(1.0) * Y₁ + c(u₁(t)) * Z₁)
    @test coefs(q, 0.0, uᵗ, vᵗ) ≈ [2, 2, 0.6]
    g[] = 10.0
    @test coefs(q, 0.0, uᵗ, vᵗ) ≈ [2, 2, 3]
    Z₂ = 5.0                        # the names of the problem win, `$` gives the others
    @test coefs((@terms [2, 2] ($Z₂ * Z₂)), 0.0, uᵗ, vᵗ) == [5]
end

@testset "forms of the equation" begin
    function dyn(f)
        pre = PreModel()
        @update! pre begin
            t ∈ [0, 1], time
            ψ ∈ C², state
            u ∈ R, control
            (X, Y, Z) = spin_matrices, operators
        end
        f(pre)
        return hamiltonian_terms(pre)
    end
    ref = dyn(p -> @update! p ψ̇(t) == -im * X₁ * ψ(t))
    @test length(ref) == 1
    @test dyn(p -> @update! p im * ψ̇(t) == X₁ * ψ(t)) == ref
    @test dyn(p -> @update! p 1im * ∂(ψ)(t) == X₁ * ψ(t)) == ref
    @test dyn(p -> @update! p ∂(ψ)(t) == -im * X₁ * ψ(t)) == ref
    @test dyn(p -> @update! p ψ̇(t) == -1im * X₁ * ψ(t)) == ref
    @test dyn(p -> @update! p ψ̇(t) == -im * 2 * X₁ * ψ(t))[1].coefficient == 2
    write = "ψ̇(t) == -im * H * ψ(t)"
    @test says(() -> dyn(p -> @update! p ψ̇(t) == X₁ * ψ(t)), "`-im`", "is missing", write)
    @test says(() -> dyn(p -> @update! p ψ̇(t) == u(t) * X₁ * ψ(t)), "`-im`", "is missing")
    @test says(() -> dyn(p -> @update! p ψ̇(t) == im * X₁ * ψ(t)), "`-im`", "is missing")
    @test says(() -> dyn(p -> @update! p ψ̇(t) == -im * ψ(t)), "Hamiltonian is missing")
    @test says(
        () -> dyn(p -> @update! p ψ̇(t) == -im * X₁ * ψ(t) - im * Y₁ * ψ(t)),
        "not a sum",
        "-im * (H₀ + H₁) * ψ(t)",
    )
    @test says(() -> dyn(p -> @update! p ψ̇(t) == -im * X₁ * ψ(0)), "last factor")
    @test says(() -> dyn(p -> @update! p ψ̇(t) == [1, 2]), "not that of the Schrödinger")
    @test says(() -> dyn(p -> @update! p ψ̇(0) == -im * X₁ * ψ(t)), "left-hand side")
    @test says(() -> dyn(p -> @update! p ψ̇₁(t) == -im * X₁ * ψ(t)), "whole state")
    @test says(() -> dyn(p -> @update! p ψ̇(t) == -im * X₁ * ψ(t), eq), "label")
    @test says(() -> dyn(p -> @update! p 2ψ̇(t) == X₁ * ψ(t)), "is not `im`")
    # a real factor next to `im`
    ħ = 2.0
    c = "put the real factor in the Hamiltonian"
    @test says(() -> dyn(p -> @update! p ψ̇(t) == -im / ħ * X₁ * ψ(t)), "not `-im`", c)
    @test says(() -> dyn(p -> @update! p ψ̇(t) == -2im * X₁ * ψ(t)), "not `-im`", c)
    @test says(() -> dyn(p -> @update! p ψ̇(t) == -2π * im * X₁ * ψ(t)), "not `-im`", c)
    @test says(() -> dyn(p -> @update! p im * ħ * ψ̇(t) == X₁ * ψ(t)), "is not `im`")
    @test dyn(p -> @update! p ψ̇(t) == -im * (X₁ / ħ) * ψ(t))[1].coefficient == 0.5
    @test says(
        () -> dyn(p -> @update! p begin
            H = X₁ + u(t) * Y₁
            ψ̇(t) == -im * H(t) * ψ(t)
        end),
        "an alias and an operator are written without argument",
    )
    # replace
    ts = dyn() do p
        @update! p ψ̇(t) == -im * (X₁ + u(t) * Y₁) * ψ(t)
        @test says(
            () -> @update!(p, ψ̇(t) == -im * Z₁ * ψ(t)), "already declared", "replace"
        )
        @update! p ψ̇(t) == -im * Z₁ * ψ(t), replace
    end
    @test length(ts) == 1 && ts[1].matrix == spin_matrices(2)[3]
    # a real problem keeps its meaning
    m = 2.0
    real_one = @def begin
        t ∈ [0, 1], time
        x ∈ R, state
        x(0) == 1
        ẋ(t) == -m * 3 * x(t)
        x(1) → min
    end
    r = [0.0]
    dynamics(real_one)(r, 0.0, 1.0, nothing, nothing)
    @test real_one isa Model && r == [-6]
    @test says(() -> @def(
        begin
            t ∈ [0, 1], time
            x ∈ R, state
            im * ∂(x)(t) == 2 * x(t)
            x(1) → min
        end
    ), "the state is real")
end

@testset "initial value" begin
    e = [1, 1im] / sqrt(2)
    function start(f, matrix=false)
        pre = PreModel()
        @update! pre t ∈ [0, 1], time
        matrix ? (@update! pre ψ ∈ L(C²), state) : (@update! pre ψ ∈ C², state)
        f(pre)
        return initial_state(pre)
    end
    @test start(p -> @update! p ψ(0) == e) == e
    @test start(p -> @update! p e == ψ(0)) == e
    @test start(p -> @update! p ψ(0) == [0, 1]) == [0, 1]
    @test start(p -> @update!(p, ψ(0) == I), true) == [1 0; 0 1]
    I = [0 1; 1 0]                          # a value of the user
    @test start(p -> @update!(p, ψ(0) == I), true) == [1 0; 0 1]
    @test start(p -> @update!(p, ψ(0) == $I), true) == I
    @test says(() -> start(p -> @update! p ψ₁(0) == 1), "as a whole", "ψ(0.0) == e")
    @test says(() -> start(p -> @update! p ψ(0) == e, start), "label")
    @test says(() -> start(p -> @update! p ψ(0) == 2e), "norm")
    @test start() do p
        @update! p ψ(0) == e
        @test says(() -> @update!(p, ψ(0) == [1, 0]), "already declared", "replace")
        @update! p ψ(0) == [1, 0], replace
    end == [1, 0]
end

const P₁ = [1 0; 0 0]
# a problem on one qubit, with a statement more, and a cost
macro qubit(set, stmts, cost=:(v₁ → min))
    return esc(quote
        @def begin
            v = (τ, v₂) ∈ R², variable
            t ∈ [0, 5], time
            ψ ∈ $set, state
            u ∈ R², control
            (X, Y, Z) = spin_matrices, operators
            ψ(0) == q₀
            ψ̇(t) == -im * (u₁(t) * X₁) * ψ(t)
            $stmts
            $(cost isa Symbol ? :(τ → min) : cost)
        end
    end)
end

@testset "costs" begin
    q₀, φ = [1, 0], [0, 1]
    qf, u, v = [0.6, 0.8im], [0.3, 0.7], [1.0, 2.0]
    q = @qubit C² (v₂ ≥ 0) (transfer_infidelity(ψ(5), φ) → min)
    @test mayer(q) == TransferInfidelity(φ)
    q = @qubit C² (v₂ ≥ 0) (
        gate_infidelity(ψ(5), φ; phase=:fixed) + ∫(expectation(ψ(t), P₁)) → min
    )
    @test mayer(q) == GateInfidelity(φ; phase=:fixed) && lagrange(q) == Expectation(P₁)
    phase = :fixed
    q = @qubit C² (v₂ ≥ 0) (OCM.Quantum.gate_infidelity(ψ(5), φ; phase) → min)
    @test mayer(q) == GateInfidelity(φ; phase=:fixed)
    # functions: a factor, another instant, a target that depends on the variable
    q = @qubit C² (v₂ ≥ 0) (2expectation(ψ(5), P₁) + τ → min)
    @test !(mayer(q) isa OCM.Quantum.AbstractFunctional) &&
        mayer(q)(q₀, qf, v) ≈ 2 * 0.36 + 1
    q = @qubit C² (v₂ ≥ 0) (expectation(ψ(0), P₁) → min)
    @test mayer(q)(q₀, qf, v) ≈ 1
    q = @qubit C² (v₂ ≥ 0) (expectation(ψ(5), v₂ * P₁) → min)
    @test mayer(q)(q₀, qf, v) ≈ 0.72
    # a function of the user with this name
    q = let expectation = (q, P) -> 7.0
        @qubit C² (v₂ ≥ 0) (expectation(ψ(5), P₁) → min)
    end
    @test mayer(q)(q₀, qf, v) == 7
    # integrals
    q = @qubit C² (v₂ ≥ 0) (∫(u₁(t)^2) + 2∫(u₂(t)) → min)
    @test !has_lagrange_cost(q) && input_cost(q)(0.0, u, v) ≈ 0.09 + 1.4
    q = @qubit C² (v₂ ≥ 0) (∫(u₁(t)^2) + ∫(abs2(ψ₂(t))) → min)
    @test !has_input_cost(q) && lagrange(q)(0.0, qf, u, v) ≈ 0.09 + 0.64
    # complex values
    q = @qubit C² (v₂ ≥ 0) (ψ(5)' * P₁ * ψ(5) → min)
    e = thrown(() -> mayer(q)(q₀, qf, v))
    @test e isa IncorrectArgument &&
        e.reason == "`(ψ(5))' * P₁ * ψ(5) → min`: the value is complex"
    q = @qubit C² (v₂ ≥ 0) (real(ψ(5)' * P₁ * ψ(5)) → min)
    @test mayer(q)(q₀, qf, v) ≈ 0.36
    @test says(() -> @qubit(C², v₂ ≥ 0, (abs2(ψ₁(2)) → min)), "interior time")
end

@testset "constraints" begin
    q₀, φ = [1, 0], [0, 1]
    q1, u, v = [0.6, 0.8im], [0.3, 0.7], [1.0, 2.0]
    kind(qu, l) = OCM.kind_symbol(OCM.declaration_kind(constraint(qu, l)))
    q = @qubit C² begin
        transfer_infidelity(ψ(5), φ) ≤ 0.01, final
        expectation(ψ(2), P₁) ≤ 0.1, interior
        abs2(ψ₁(2)) + v₂ ≤ 9, again
        abs2(ψ₂(τ)) ≤ 0.2, free
        u₁(t)^2 + u₂(t)^2 ≤ 1, input
        τ^2 + v₂ ≤ 1, static
        expectation(ψ(t), P₁) ≤ 0.3, path
        abs2(ψ1(t)) + u₁(t) ≤ 0.1, entry
        abs2(ψ(0)' * ψ(5)) ≥ 0.9, boundary
        -1 ≤ u₁(t) ≤ 1, box
        0 ≤ τ ≤ 5, vbox
    end
    @test [kind(q, l) for l in (:final, :interior, :again, :free)] == fill(:point, 4)
    @test [kind(q, l) for l in (:input, :static, :path, :entry, :boundary, :box, :vbox)] == [:input, :static, :path, :path, :boundary, :control, :variable]
    @test constraint(q, :final).f == TransferInfidelity(φ) &&
        constraint(q, :final).time == "tf"
    @test constraint(q, :interior).f == Expectation(P₁)
    @test constraint(q, :interior).time == constraint(q, :again).time == "t₁"
    @test constraint(q, :free).time == "τ"
    @test length(OCM.interior_points(times(q))) == 2
    @test value(q, :again, q1, v) ≈ [2.36] && value(q, :free, q1, v) ≈ [0.64]
    @test value(q, :static, v) == [3] && value(q, :input, 0.0, u, v) ≈ [0.58]
    @test value(q, :entry, 0.0, q1, u, v) ≈ [0.66]
    @test value(q, :boundary, q₀, q1, v) ≈ [0.36]
    # targets
    q = @qubit C² begin
        ψ(5) == φ, whole
        ψ₁(5) == 0, first
        ψ[1:2](2) == [0, im], interior
        ψ(5)[2] == 1, second
        ψ[end](5) == 1, last
        ψ₁(t) == 0, always
    end
    @test constraint(q, :whole).equals == φ && constraint(q, :interior).equals == [0, im]
    @test constraint(q, :interior).time == "t₁"
    @test constraint(q, :first).f.rg == 1:1
    @test constraint(q, :second) == constraint(q, :last)
    @test kind(q, :always) === :path && value(q, :always, 0.0, q1, u, v) == [0.6, 0]
    always! = block_function(constraint_block(q, :path))
    @test allocs(always!, zeros(2), 0.0, q1, u, v) == 0
    # entries of a matrix
    q₀ = [1 0; 0 1]
    q = @qubit L(C²) begin
        ψ(5) == [0 1; 1 0], whole
        ψ[1, 2](5) == im, entry
        ψ[:, 1](5) == [0, 1], column
        ψ(5)[end, 1] == 1, corner
        abs2(ψ[2, end](t)) ≤ 0.5, path
        abs2.(ψ[:, 1](5)) ≤ [1, 1], both
    end
    U = [0.6 0.8im; 0.8im 0.6]
    @test constraint(q, :entry).f.rg == (1:1, 2:2) &&
        constraint(q, :column).f.rg == (1:2, 1:1)
    @test constraint(q, :corner).f.rg == (2:2, 1:1)
    @test value(q, :path, 0.0, U, u, v) ≈ [0.36] && value(q, :both, U, v) ≈ [0.36, 0.64]
    @test says(() -> @qubit(L(C²), ψ[1](5) == 0), "two indices")
    @test says(() -> @qubit(L(C²), abs2(ψ[3, 1](5)) ≤ 1), "outside")
    @test says(() -> @qubit(L(C²), ψ[1, 3](5) == 0), "outside")
    q₀ = [1, 0]
    @test says(() -> @qubit(C², ψ[1, 1](5) == 0), "one index")
    @test says(() -> @qubit(C², ψ(5) == [1, 0, 0]), "2 entries", "3")
    @test says(() -> @qubit(C², abs2(ψ₁(2)) + abs2(ψ₁(3)) ≤ 1), "several interior times")
    @test says(() -> @qubit(C², abs2(ψ₁(2)) + abs2(ψ₁(5)) ≤ 1), "several instants")
    @test says(() -> @qubit(C², abs2(ψ₁(7)) ≤ 1), "outside the interval")
    @test says(() -> @qubit(C², abs2(ψ₁(2)) + u₁(t) ≤ 1), "mixes the current time")
    s = 2.0
    @test says(() -> @qubit(C², abs2(ψ₁(s)) ≤ 1), "outside the block", "\$s")
    q = @qubit C² (abs2(ψ₁($s)) ≤ 1)
    @test OCM.time_value(only(OCM.interior_points(times(q))), nothing) == 2
    q = @qubit C² (real(ψ₁(5)) == 0)
    @test value(q, :point_1, q1, v) == [0.6]
    q = @qubit C² (ψ₁(5) + ψ₂(5) == 0)
    @test_throws IncorrectArgument value(q, :point_1, q1, v)
end

@testset "errors" begin
    J, d32 = 1.0, [3, 2]
    @test says(
        () -> @terms([2, 2], Z₁Z₂),
        "the product of operators is written with `*`",
        "`Z₁*Z₂`",
    )
    @test says(() -> @terms([2, 2], J * Z1X2^2), "written with `*`", "`Z1*X2`")
    @test says(() -> @terms([2, 2], a₁a₂'), "written with `*`", "`a₁*a₂`")
    @test says(() -> @terms([2, 2], Z₃), "there is no site 3: the problem has 2 sites")
    @test says(() -> @terms([2, 2], Z[3]), "there is no site 3: the problem has 2 sites")
    @test says(() -> @terms([2], Z₀), "there is no site 0: the problem has 1 site")
    @test says(
        () -> @terms([2, 2], u₁(t) * a₁),
        "the matrix on site 1 is not Hermitian",
        "write `u₁(t)*(a₁ + a₁')`",
    )
    @test says(() -> @terms([2, 2], J * a₁' * a₂), "on sites (1, 2) is not Hermitian")
    # each suggestion is accepted, and gives a real coefficient
    z = 0.5im
    @test says(() -> @terms([2, 2], u₁(t) * im * a₁), "write `u₁(t)*(im*a₁ + (im*a₁)')`")
    @test says(() -> @terms([2, 2], u₁(t) * z * a₁), "write `u₁(t)*(z*a₁ + (z*a₁)')`")
    @test length(hamiltonian_terms(@terms([2, 2], u₁(t) * (im * a₁ + (im * a₁)')))) == 1
    @test length(hamiltonian_terms(@terms([2, 2], u₁(t) * (z * a₁ + (z * a₁)')))) == 1
    z₁ = z
    @test says(() -> @terms([2, 2], u₁(t) * z₁ * a₁), "write `u₁(t)*(z₁*a₁ + (z₁*a₁)')`")
    @test says(() -> @terms([2, 2], ∑(u₁(t) * z * a[i] for i in 1:2)), "gather the summand")
    @test says(
        () -> @terms([2, 2], ∑(u₁(t) * J * a[i] for i in 1:2)), "`u₁(t)*J*(a[i] + (a[i])')`"
    )
    @test says(() -> @terms([2, 2], -u₁(t) * a₁), "write `-(u₁(t)*(a₁ + a₁'))`")
    remove = "remove the factor `im`, or add one"
    @test says(() -> @terms([2, 2], Z₁ + u₁(t) * im * X₁), remove)
    @test says(() -> @terms([2, 2], u₁(t) * (a₁ - a₁')), remove)
    @test says(() -> @terms([2, 2], X₁(t)), "without argument")
    @test says(
        () -> @terms([2, 2], LinearAlgebra.exp(u₁(t) * X₁)), "write the Hamiltonian with"
    )
    both = "`real(c)*(A + A') + imag(c)*im*(A - A')`"
    @test says(() -> @terms([2, 2], (u₁(t) + im * u₂(t)) * a₁), both)
    @test says(() -> @terms([2, 2], u₁(t) * exp(im * t) * a₁), both)
    @test says(() -> @terms([2, 2], (u₁(t) * a₁)' + u₁(t) * a₁), "gather the summand")
    rotating = @def begin
        t ∈ [0, 1], time
        ψ ∈ C³, state
        u ∈ R², control
        a = ladder_matrix, operator
        ψ(0) == [1, 0, 0]
        ψ̇(t) == -im * (u₁(t) * (a₁ + a₁') + u₂(t) * im * (a₁ - a₁')) * ψ(t)
        ∫(u₁(t)^2) → min
    end
    A = ladder_matrix(3)
    @test hamiltonian_matrix(rotating, 0.0, [0.3, 0.4], nothing) ≈
        (0.3 + 0.4im) * A + (0.3 - 0.4im) * A'
    complex_one = @update rotating begin
        ψ̇(t) == -im * (u₁(t) * exp(im * t) * (a₁ + a₁')) * ψ(t), replace
    end
    e = thrown(() -> hamiltonian_matrix(complex_one, 0.1, [0.3, 0.4], nothing))
    @test e isa IncorrectArgument &&
        e.reason ==
          "the coefficient, with `exp(im * t)`, of a term is a ComplexF64, not a real number"
    Hfull = diagm(ones(4))
    @test says(() -> @terms([2, 2], Hfull + X₁), "as in `W[1, 2]`")
    @test says(
        () -> @terms([2, 2], exp(u₁(t) * Z₁)),
        "not a sum of products of a real coefficient and operators",
    )
    @test says(() -> @terms([2, 2], Z₁ + u₁(t)), "the summand `u₁(t)` has no operator")
    @test says(() -> @terms([2, 2], Z₁ + J), "the summand `J` has no operator")
    @test says(
        () -> @terms([2, 2], J / 2Z₁ * Z₂),
        "J/(2Z₁)",
        "division by an operator",
        "write `(J/2)*Z₁*Z₂`",
    )
    @test says(
        () -> @terms(d32, W[1, 2]),
        "the matrix is 4 × 4, and the sites (1, 2) have dimensions (3, 2), hence 6 × 6",
    )
    @test says(() -> @terms([2, 2], J * Z), "the operator `Z` has no site", "`Z₁`")
    @test says(() -> @terms([2, 2], J * Z[1, 2]), "one site")
    @test says(() -> @terms([2, 2], Z[1.5]), "not integers")
    @test says(() -> @terms([2, 2], Z₁^-1), "nonnegative integer")
    @test says(() -> @terms([2, 2], M * Z₁), "not a number", "operator")
    @test says(() -> @terms([2, 2], abs2(U[1, 1](t)) * Z₁), "contains the state")
    @test says(() -> @terms([2, 2], ∑(Z[b] for b in 1:v₁)), "range", "`v₁`")
    @test says(() -> @terms([2, 2], X₁ - X₁ + a₁ - a₁), "has no term")
    @test says(() -> @terms([2, 2], ∑(Z[b] for b in 1:0)), "has no term")
    q₀ = [1, 0]
    @test says(
        () -> @qubit(C², v₂ ≥ 0, (X₁ * ψ(5) → min)),
        "operators stand in the Hamiltonian, or in the second argument of `expectation`",
        "expectation(ψ(t), P)",
    )
    @test says(
        () -> @qubit(C², ψ₁(t) ≤ 0.1),
        "an entry of the state is complex, and has no order",
        "write `abs2(ψ₁(t)) ≤",
    )
    @test says(() -> @qubit(C², 0 ≤ ψ₁(5) ≤ 0.1), "has no order")
    @test says(() -> @qubit(C², ψ(5) ≤ [1, 1]), "have no order", "abs2.(ψ(5))")
    @test says(() -> @qubit(C², ψ₁(0) == 1), "the initial state is given as a whole")
    one_name() = @def begin
        t ∈ [0, 1], time
        U ∈ L(C²), state
        Z = spin_matrices, operator
        U̇(t) == -im * Z₁ * U(t)
        abs2(U[1, 1](1)) → min
    end
    @test says(one_name, "1 name is given for 3 matrices")
    # as many matrices as names
    σ = spin_matrices(2)
    from(source) = @def begin
        t ∈ [0, 1], time
        U ∈ L(C²), state
        (X, Y, Z) = source, operators
        U̇(t) == -im * (X₁ + 2Z₁) * U(t)
        gate_infidelity(U(1), σ[1] * 2) → min
    end
    ref = hamiltonian_terms(from(spin_matrices))
    @test hamiltonian_terms(from(σ)) == ref == hamiltonian_terms(from(collect(σ)))
    e = thrown(() -> from(σ[1:2]))
    @test e isa IncorrectArgument && occursin("3 names are given for 2 matrices", e.reason)
    @test thrown(() -> from((σ[1], σ[2], ones(2, 3)))) isa IncorrectArgument
    # a name that is also a value of the user
    both(f) = says(f, "and also a value defined outside the block", "for the operator")
    X1 = 3.0
    @test both(() -> @terms([2, 2], X1 * Z₁))
    @test both(() -> @terms([2, 2], Z₁ + X1))
    @test length(hamiltonian_terms(@terms([2, 2], Z1 + X₁))) == 2      # no such value
    @test hamiltonian_terms(@terms([2, 2], $X1 * Z₁))[1].coefficient == 3
    @test length(hamiltonian_terms(@terms([2, 2], X[1] * Z₂ + X₂))) == 2
    # targets: the norm, and the identity
    goal(φ) = @qubit C² (ψ(5) == φ, goal) (abs2(ψ₁(5)) → min)
    @test constraint(goal([1, 1] / sqrt(2)), :goal) isa Any
    @test says(() -> goal([1, 1]), "the target has norm 1.41", "divide it by its norm")
    @test says(() -> @qubit(C², ψ₁(5) == 2, abs2(ψ₁(5)) → min), "has norm 2.0 on 1 entry")
    @test says(() -> @qubit(C², ψ₁(t) == 2, abs2(ψ₁(5)) → min), "has norm 2.0 on 1 entry")
    @test says(() -> @qubit(C², ψ(5) == I, abs2(ψ₁(5)) → min), "not a square matrix")
    identity(cost) = @def begin
        t ∈ [0, 1], time
        U ∈ L(C²), state
        X = [0 1; 1 0], operator
        U̇(t) == -im * X₁ * U(t)
        U(1) == I, goal
        gate_infidelity(U(1), cost) → min
    end
    E = diagm(ones(2))
    q = identity(LinearAlgebra.I)
    @test mayer(q) == GateInfidelity(E) && q == identity(E)
    @test constraint(q, :goal).equals == E
    q = let I = [0 1; 1 0]                      # a value of the user
        @def begin
            t ∈ [0, 1], time
            U ∈ L(C²), state
            X = [0 1; 1 0], operator
            U̇(t) == -im * X₁ * U(t)
            U(1) == I, goal
            gate_infidelity(U(1), I) → min
        end
    end
    @test constraint(q, :goal).equals == mayer(q).target == [0 1; 1 0]
    whole = Number[1, 0im]
    @test @qubit(C², ψ(t) == whole, abs2(ψ₁(5)) → min) isa quModel
    J = LinearAlgebra.I
    e = thrown(() -> @qubit(C², v₂ ≥ 0, expectation(ψ(5), J) → min))
    @test occursin("the operator must be a matrix", sprint(showerror, e))
    X0 = 2.0
    @test says(
        () -> @terms([2, 2], X0 * Z₁), "site 0, which does not exist", "write `\$X0`"
    )
    # operators that are not declared
    declare = "if `N` is an operator, declare it: `N = …, operator`"
    @test says(() -> @terms([2, 2], J * N₁), "`N₁` is not defined", declare)
    @test says(() -> @terms([2, 2], J * N1), "`N1` is not defined", declare)
    @test says(() -> @terms([2, 2], ∑(N[b] for b in 1:2)), "`N` is not defined", declare)
    @test says(() -> @terms([2, 2], Z₁ + u₁(t) * (N₁ + N₁')), "`N₁` is not", declare)
    @test says(() -> @terms([2, 2], 2 * (N[1] + N[2])), "`N` is not defined", declare)
    @test says(() -> @terms([2, 2], u₁(t) * ∑(N[b] for b in 1:2)), declare)
    # no advice that would be refused, as the name of an operator has no digit
    for f in (
        () -> @terms([2, 2], Z₁ + Z₁N₂),
        () -> @terms([2, 2], Z₁ + N1[2]),
        () -> @terms([2, 2], sqrt(N₁) * Z₁),
    )
        @test says(f, "cannot be evaluated: UndefVarError")
    end
    @test_throws "1 name is given for 2 matrices" operator!(
        (p=PreModel(); quantum_state!(p, [2], :state); p), :A, [[0 1; 1 0], [1 0; 0 1]]
    )
    @test says(() -> @terms([2, 2], not_defined * Z₁), "cannot be evaluated: UndefVarError")
    @test says(() -> @terms([2, 2], sqrt(-1.0) * Z₁), "cannot be evaluated: DomainError")
    # `operator` and `operators` are the same word
    one, several = map((
        () -> @def(
            begin
                t ∈ [0, 1], time
                U ∈ L(C²), state
                (X, Y, Z) = spin_matrices, operator
                U̇(t) == -im * Z₁ * U(t)
                abs2(U[1, 1](1)) → min
            end
        ),
        () -> @def(
            begin
                t ∈ [0, 1], time
                U ∈ L(C²), state
                (X, Y, Z) = spin_matrices, operators
                U̇(t) == -im * Z₁ * U(t)
                abs2(U[1, 1](1)) → min
            end
        ),
    )) do f
        f()
    end
    @test operators(one) == operators(several)
    @test only(hamiltonian_terms(one)).matrix == only(hamiltonian_terms(several)).matrix
    # an alias with the name of an operator; several errors at once
    e = thrown() do
        @def begin
            t ∈ [0, 1], time
            U ∈ L(C²), state
            (X, Y, Z) = spin_matrices, operators
            Z₁ = 2
            U̇(t) == -im * X₁ * U(t)
            abs2(U[1, 1](1)) → min
        end
    end
    @test e isa ParsingError && occursin("is an operator", only(e.issues).reason)
    e = thrown(() -> @qubit(
        C²,
        begin
            ψ₁(t) ≤ 0.1
            ψ₁(0) == 1
            X₁ ≤ 1
        end
    ))
    @test e isa ParsingError && length(e.issues) == 3
    # what is missing is a statement
    e = thrown() do
        @def begin
            t ∈ [0, 1], time
            ψ ∈ C², state
            abs2(ψ₁(1)) → min
        end
    end
    @test e isa InconsistentModel
    @test any(i -> occursin("-im * H * ψ(t)", i.suggestion), e.issues)
end

@testset "operators" begin
    pre = PreModel()
    @update! pre begin
        t ∈ [0, 1], time
        U ∈ L(C²), state
        (Sx, Sy, Sz) = spin_matrices, operators
        n = [0 0; 0 1], operator
    end
    @test collect(keys(operators(pre))) == [:Sx, :Sy, :Sz, :n]
    @test says(() -> @update!(pre, n=([1 0; 0 0], operator)), "already declared", "replace")
    @update! pre n = [1 0; 0 0], operator, replace
    @test operators(pre)[:n] == [1 0; 0 0]
    @update! pre n, remove
    @test !haskey(operators(pre), :n)
    @test says(() -> @update!(pre, Z1=([1 0; 0 0], operator)), "contains a digit")
    @test says(() -> @update!(pre, U=([1 0; 0 0], operator)), "already used")
    # an update uses the operators of the model
    @update! pre begin
        U̇(t) == -im * Sx₁ * U(t)
        abs2(U[1, 1](1)) → min
    end
    qu = build(pre)
    new = @update qu U̇(t) == -im * (Sx₁ + 2Sz₁) * U(t), replace
    @test length(hamiltonian_terms(new)) == 2 && length(hamiltonian_terms(qu)) == 1
end

@testset "indices and factors of a Hamiltonian" begin
    X = spin_matrices(2)[1]
    K, k = [1.0, 2.0, 3.0], Ref(1)
    at(q, t, u, v) = only((a=zeros(1); hamiltonian_coefficients(q)(a, t, u, v); a))
    # a table read at an index that depends on the problem
    q = @terms [2] (K[1 + floor(Int, 2t)] * X₁)
    @test [at(q, t, uᵗ, vᵗ) for t in (0.1, 0.6)] == [1, 2] && !is_autonomous(q)
    q = @terms [2] (K[1 + floor(Int, v₁)] * X₁)
    @test at(q, 0.0, uᵗ, [2.5, 0]) == 3
    # components: the last one, and those that a value of the user gives, read at each call
    @test at((@terms [2] (v[end] * X₁)), 0.0, uᵗ, vᵗ) == 0.4
    @test at((@terms [2] (u[end - 1](t) * X₁)), 0.0, uᵗ, vᵗ) == 0.7
    q = @terms [2] (v[k[]] * u[k[]](t) * X₁)
    @test at(q, 0.0, uᵗ, vᵗ) ≈ 0.27
    k[] = 2
    @test at(q, 0.0, uᵗ, vᵗ) ≈ 0.28
    @test says(() -> @terms([2], ∑(u[b](t) * X₁ for b in 1:5)), "4 is outside", "1:3")
    @test says(() -> @terms([2], ∑(v[b] * X₁ for b in 1:5)), "3 is outside", "1:2")
    # quotients
    @test at((@terms [2] (X₁ / (v₁ / v₂))), 0.0, uᵗ, vᵗ) ≈ 0.4 / 0.9
    @test at((@terms [2] (X₁ / (2 / (v₁ / v₂)))), 0.0, uᵗ, vᵗ) ≈ 0.9 / 0.8
    # a site is not a name of the problem, even if the user has a value with this name
    v₁, t = 2, 1
    @test says(() -> @terms([2, 2], X[v₁]), "the site contains `v₁`", "\$v₁")
    @test says(() -> @terms([2, 2], X[t]), "the site contains `t`")
    @test says(() -> @terms([2, 2], X[end]), "`end` is not a site")
    @test only(hamiltonian_terms(@terms [2, 2] X[$v₁])).sites == [2]
    # a summand whose constants are zero
    J = [0 1 0; 0 0 1; 0 0 0]
    q = @terms [2, 2, 2] ∑(
        0.5 * (J[b, c] * X[b] * X[c] + J[b, c] * Y[b] * Y[c]) for b in 1:3 for
        c in (b + 1):3
    )
    @test [h.sites for h in hamiltonian_terms(q)] == [[1, 2], [2, 3]]
    # a time whose name ends with a digit
    q = @def begin
        t₁ ∈ [0, 1], time
        U ∈ L(C²), state
        X = $X, operator
        U̇(t₁) == -im * (t₁ * X₁) * U(t₁)
        abs2(U[1, 1](1)) → min
    end
    @test coefs(q, 0.3, nothing, nothing) == [0.3] && !is_autonomous(q)
end

@testset "statements that still hold" begin
    same(a, b) =
        hamiltonian_matrix(a, 0.0, nothing, nothing) ==
        hamiltonian_matrix(b, 0.0, nothing, nothing)
    q = @def begin
        t ∈ [0, 2], time
        ψ ∈ C², state
        n = [0 0; 0 1], operator
        ψ(0) == [1, 0]
        ψ̇(t) == -im * n₁ * ψ(t)
        abs2(ψ₁(1)) ≤ 0.5, mid
        abs2(ψ₁(2)) → min
    end
    items(q) = [r.item for r in OCM.statements(q)]
    complete = OCM.has_complete_definition
    @test complete(q)
    # the terms were made with the former matrix
    again = "write the equation again in the same block"
    @test says(() -> @update(q, n=([5 0; 0 7], operator, replace)), "operator `n`", again)
    @test says(() -> (@update q begin
        n, remove
    end), "written with the operator `n`", again)
    r = @update q begin
        n = [5 0; 0 7], operator, replace
        ψ̇(t) == -im * n₁ * ψ(t), replace
    end
    @test !same(q, r) && complete(r) && operators(r)[:n] == [5 0; 0 7]
    # the same matrix, or an operator that the equation does not use
    same_matrix = operators(q)[:n]
    @test complete(@update q n = same_matrix, operator, replace)
    r = @update q m = [0 1; 1 0], operator
    r = @update r m = [1 0; 0 1], operator, replace
    @test complete(@update r m, remove)
    # with the setters, the terms hold their matrices
    r = rebuild(p -> operator!(p, :n, [5 0; 0 7]; replace=true), q)
    @test same(q, r) && !complete(r) && !((:dynamics,) in items(r))
    @test !complete(@update r abs2(ψ₂(1)) ≤ 0.9, other)
    # another interval: `ψ₁(1)` would be the final state
    r = @update q t ∈ [0, 1], time, replace
    @test !((:constraint, :mid) in items(r)) && !complete(r)
    # the interior time is removed with its constraint
    @test complete(@update q mid, remove)
    # names of the interior times: not those of other components
    q = @def begin
        v = (t₁, t₂) ∈ R², variable
        t ∈ [0, 5], time
        ψ ∈ C², state
        X = [0 1; 1 0], operator
        ψ(0) == [1, 0]
        ψ̇(t) == -im * X₁ * ψ(t)
        abs2(ψ₁(2)) ≤ 1, a
        abs2(ψ₁(t₁)) ≤ 1, b
        abs2(ψ₁(t₂)) ≤ 1, c
        t₁ + t₂ → min
    end
    @test [constraint(q, l).time for l in (:a, :b, :c)] == ["t₃", "t₁", "t₂"]
    @test complete(q)
    # a name given by hand is not in the statements
    pre = PreModel()
    @update! pre begin
        t ∈ [0, 5], time
        ψ ∈ C², state
        X = [0 1; 1 0], operator
        ψ(0) == [1, 0]
    end
    time_point!(pre, "half"; t=2)
    @update! pre begin
        ψ̇(t) == -im * X₁ * ψ(t)
        abs2(ψ₁(2)) ≤ 1, a
        abs2(ψ₁(5)) → min
    end
    @test constraint(build(pre), :a).time == "half" && !complete(pre)
end

# a problem on two qubits, with statements more
macro pair(stmts...)
    return esc(quote
        @def begin
            v ∈ R, variable
            t ∈ [0, 1], time
            ψ ∈ C² ⊗ C², state
            u ∈ R, control
            (X, Y, Z) = spin_matrices, operators
            a = ladder_matrix, operator
            ψ(0) == e
            ψ̇(t) == -im * (Z₁ * Z₂ + u(t) * X₁) * ψ(t)
            $(stmts...)
        end
    end)
end

@testset "operators in an expectation" begin
    e, qf = [1, 0, 0, 0], [3, 1im, 2, 1] / sqrt(15)
    σx, σy, σz = spin_matrices(2)
    b, E = ladder_matrix(2), diagm(ones(2))
    Mz = kron(σz, E)
    mean(P) = real(qf' * P * qf)
    value(q) = mayer(q)(e, qf, 3.0)
    # a functional when it is the whole formula, a function otherwise
    q = @pair(
        (expectation(ψ(0.5), X₁ * X₂) ≤ 0.1, middle),
        (expectation(ψ(t), Z1) + v ≤ 1, path),
        (expectation(ψ(1), ∑(Z[k] for k in 1:2)) → min)
    )
    @test mayer(q) isa Expectation
    @test value(q) ≈ mean(kron(σz, E) + kron(E, σz))
    P = OCM.Quantum.LocalOperator([2, 2], (1, 2), kron(σx, σx))
    @test constraint(q, :middle).f == Expectation(P)
    r = [0.0]
    OCM.block_function(constraint_block(q, :path))(r, 0.0, qf, 0.0, 3.0)
    @test r[1] ≈ mean(Mz) + 3
    @test OCM.has_complete_definition(q)
    q = @pair(v * expectation(ψ(1), a₁ * a₂' + a₁' * a₂ + 1) - 2expectation(ψ(1), Y₂) → min)
    @test value(q) ≈ 3 * (mean(kron(b, b') + kron(b', b)) + 1) - 2 * mean(kron(E, σy))
    g = mayer(q)
    @test allocs(g, e, qf, 3.0) == 0
    @test @inferred(g(e, qf, 3.0)) isa Float64
    # a matrix is checked once, when the block is run
    q = @pair(2expectation(ψ(1), Mz) → min)
    @test value(q) ≈ 2 * mean(Mz)
    @test any(s -> s isa OCM.Syntax.Prepared, mayer(q).s)
    q = @pair(2OCM.Quantum.expectation(ψ(1), Z₂) → min)
    @test value(q) ≈ 2 * mean(kron(E, σz))
    @test says(() -> @pair(2expectation(ψ(1), Mz + Z₂) → min), "not a number")
    # errors
    @test says(
        () -> @pair(expectation(ψ(1), v * Z₁) → min),
        "contains `v`",
        "v*expectation(ψ(t), Z₁)",
    )
    @test says(() -> @pair(expectation(ψ(1), Z) → min), "the operator `Z` has no site")
    @test says(() -> @pair(expectation(ψ(1), kron(Z₁, 2)) → min), "not a sum of products")
    @test says(() -> @pair(expectation(ψ(1), 2kron(Z₁, 2)) → min), "not a sum of products")
    @test says(() -> @pair(expectation(ψ(1), Z₃) → min), "there is no site 3")
    @test says(
        () -> @pair(sum(expectation(ψ(1), Z[k]) for k in 1:2) → min), "with the sums inside"
    )
    err = thrown(() -> @pair(2expectation(ψ(1), a₁) → min))
    @test err isa IncorrectArgument && occursin("not Hermitian", err.reason)
    # updates: what is written with an operator that changes
    q = @pair((2expectation(ψ(1), Y₁) ≤ 0.1, bound), (expectation(ψ(1), Y₂) → min))
    new = [0 1; 1 0]
    @test says(() -> @update(q, Y=(new, operator, replace)), "with the operator `Y`")
    q2 = @update q begin
        Y = new, operator, replace
        2expectation(ψ(1), Y₁) ≤ 0.1, bound, replace
        expectation(ψ(1), Y₂) → min, replace
    end
    @test value(q2) ≈ mean(kron(E, new))
    # the sites change, with the same dimension
    pre = PreModel(@pair(2expectation(ψ(1), Y₁) → min))
    quantum_state!(pre, [4], :state, "ψ"; replace=true)
    @test any(i -> occursin("on sites of dimensions (2, 2)", i.reason), validate(pre))
end

@testset "initial time, time and variable" begin
    q₀ = [1, 0]
    @test says(
        () -> @qubit(C², abs2(ψ₂(0)) ≤ 0.5), "the state is known at the initial time"
    )
    q = @qubit C² (abs2(ψ₂(0)) + v₂ ≤ 0.5, c)
    @test OCM.kind_symbol(OCM.declaration_kind(constraint(q, :c))) === :boundary
    q = @qubit C² (v₂ * t ≤ 1, c)
    @test OCM.kind_symbol(OCM.declaration_kind(constraint(q, :c))) === :input
    r = [0.0]
    OCM.block_function(constraint_block(q, :input))(r, 2.0, [0.0, 0.0], [1.0, 3.0])
    @test r == [6.0] && !is_autonomous(q)
    @test says(() -> @qubit(C², t ≤ 1), "depends on the time only")
    # here the suggestion can be followed
    @test says(() -> @qubit(C², t ≤ v₂), "both sides", "write `t - v₂ ≤ 0`")
    @test constraint_labels(@qubit C² (t - v₂ ≤ 0, c)) == [:c]
end

@testset "interior times that are no longer used" begin
    q₀ = [1, 0]
    interior(q) = [OCM.time_value(p, nothing) for p in OCM.interior_points(times(q))]
    q = @qubit C² (abs2(ψ₂(2)) ≤ 0.5, c)
    @test interior(q) == [2]
    @test isempty(interior(@update(q, (c, remove))))
    r = @update q (abs2(ψ₂(3)) ≤ 0.5, c, replace)
    @test interior(r) == [3] && OCM.has_complete_definition(r)
    r = @update q begin
        c, remove
        t ∈ [0, 1], time, replace
    end
    @test isempty(interior(r))
    r = @update q begin
        abs2(ψ₂(0.5)) ≤ 0.5, c, replace
        t ∈ [0, 1], time, replace
    end
    @test interior(r) == [0.5]
    # a time declared by the user stays
    pre = PreModel(q)
    time_point!(pre, "mine"; t=1.0)
    @update! pre c, remove
    @test [OCM.name(p) for p in OCM.interior_points(pre.times)] == ["mine"]
end

@testset "constants that are zero" begin
    J = [0 1 0; 0 0 0; 0 0 0]
    q = @terms [2, 2, 2] ∑(J[a, b] * Z[a] * Z[b] for a in 1:3 for b in (a + 1):3)
    @test [t.sites for t in hamiltonian_terms(q)] == [[1, 2]]
    g = 0.0
    @test length(hamiltonian_terms(@terms([2, 2], g * a₁ + u₁(t) * (a₁ + a₁')))) == 1
    @test hamiltonian_terms(@terms([2, 2], g * Z₁))[1].coefficient == 0
end

@testset "prepared operators: inside other calls, parts of the state, equality" begin
    e, qf = [1, 0, 0, 0], [3, 1im, 2, 1] / sqrt(15)
    M2, φ = [1 0; 0 -1], [0.6, 0.8]
    Mz = kron(M2, [1 0; 0 1])
    value(q) = mayer(q)(e, qf, 2.0)
    q = @pair(transfer_infidelity(ψ(1), expectation(e, Mz) * e) → min)
    @test mayer(q) isa TransferInfidelity && value(q) ≈ 1 - 9 / 15
    q = @pair(expectation(ψ(1), expectation(e, Mz) * 2Mz) → min)
    @test mayer(q) isa Expectation && value(q) ≈ 2real(qf' * Mz * qf)
    # a matrix for a part of the state, or for a constant
    @test value(@pair(expectation(ψ(1)[1:2], M2) + v → min)) ≈ 8 / 15 + 2
    @test value(@pair(v * expectation(φ, M2) → min)) ≈ 2 * (0.36 - 0.64)
    # the size for the whole state is checked when the block is run
    @test says(() -> @pair(2expectation(ψ(1), M2) → min), "the operator is 2 × 2")
    @test says(() -> @pair(2expectation(ψ(t), M2) ≤ 1, v → min), "the operator is 2 × 2")
    @test says(
        () -> @pair(expectation(ψ(1), expectation(e, Z₁) * Z₁) → min),
        "write the operator with",
    )
    # compared by value
    make() = @pair((2expectation(ψ(1), Z₁) ≤ 0.5), (2expectation(ψ(1), Mz) → min))
    @test make() == make() && hash(mayer(make())) == hash(mayer(make()))
    changed(M) = @pair(2expectation(ψ(1), M) → min)
    @test changed(Mz) != changed(2Mz)
    # a local name that is also that of an operator
    q = @pair((sum(Y * v for Y in 1:2) ≤ 1, c), (v → min))
    @test @update(q, Y=(M2, operator, replace)) isa quModel
    @test says(
        () -> @pair(∫(expectation(ψ(t), u(t) * Z₁)) → min), "contains `u`", "factor `c`"
    )
end

@testset "interior times: order, and those of the user" begin
    e = [1, 0, 0, 0]
    points(q) = [OCM.name(p) for p in OCM.interior_points(times(q))]
    q = @pair((abs2(ψ₂(0.3)) ≤ 0.5, c), (abs2(ψ₂(0.6)) ≤ 0.5, d), (v → min))
    r = @update q (abs2(ψ₂(0.3)) ≤ 0.4, c, replace)
    @test points(r) == points(q) == ["t₁", "t₂"] && OCM.has_complete_definition(r)
    r = @update q begin
        t ∈ [0, 2], time, replace
        abs2(ψ₂(0.3)) ≤ 0.4, c, replace
    end
    @test points(r) == ["t₁", "t₂"]
    pre = PreModel(@pair(v → min))
    time_point!(pre, "mid"; ind=1)
    time_point!(pre, "t₁"; t=0.3)
    @update! pre begin
        abs2(ψ₂(v)) ≤ 0.5, c
        abs2(ψ₂(0.3)) ≤ 0.5, d
    end
    @update! pre begin
        c, remove
        d, remove
    end
    @test [OCM.name(p) for p in OCM.interior_points(pre.times)] == ["mid", "t₁"]
end

struct OtherFunctional <: OCM.Quantum.AbstractFunctional end
(::OtherFunctional)(q, ext...) = 0.0

@testset "texts" begin
    e = [1, 0, 0, 0]
    q = @pair((∫(u(t)^2) → min))
    @test sprint(show, OCM.statements(q)[1]) == "StatementRecord(v ∈ R, variable)"
    @test sprint(show, hamiltonian_terms(q)[2].coefficient) == "Coefficient(1 factor)"
    @test hamiltonian_terms(q)[2].text.product === Symbol("u(t)")
    @test sprint(show, OCM.objective(q)) == "ObjectiveFunction(minimise InputCostTerm)"
    pre = PreModel(q)
    control!(pre, 2; replace=true)
    @test "`u(t)` was written for a control of dimension 1, which now has dimension 2" in
        reasons(pre)
    pre = PreModel(q)
    remove_control!(pre)
    @test "`u(t)` was written for a control of dimension 1, which now is removed" in
        reasons(pre)
    pre = PreModel(q)
    objective!(pre, :min; mayer=OtherFunctional(), replace=true)
    @test occursin("minimise OtherFunctional(ψ(tf))", sprint(show, MIME("text/plain"), pre))
    pre = PreModel()
    quantum_state!(pre, [2], :propagator)
    @test_throws "no operator is declared" remove_operator!(pre, :W)
    @test_throws "the Hamiltonian has no term" remove_hamiltonian_term!(pre, :W)
    @test_throws "2 times the identity" constraint!(pre, :point; equals=2LinearAlgebra.I)
    @test says(() -> @def(
        begin
            t ∈ C, time
        end
    ), "the time is real", "t ∈ [t0, tf], time")
    @test says(
        () -> @def(
            begin
                ψ ∈ Complex^2, state
            end
        ), "the set `Complex^2` is not understood"
    )
end

@testset "opposite of a sum, vector of values" begin
    q₀ = [1, 0]
    X, _, Z = spin_matrices(2)
    H = @terms [2] (-(Z₁ + u₁(t) * X₁))
    @test full(H) ≈ -(Z + uᵗ[1] * X)
    q = @qubit C² ([abs2(ψ₁(1.0)), v₂] ≤ [1, 2], c)
    r = zeros(2)
    constraint(q, :c).f(r, [0.6, 0.8], [0.0, 3.0])
    @test r ≈ [0.36, 3]
end

@testset "operators in the bounds" begin
    e, M2 = [1, 0, 0, 0], [0 1; 1 0]
    for q in (
        @pair((abs2(ψ₂(1)) ≤ 2 + expectation(e, Y₁), c), (v → min)),
        @pair((ψ₁(1) == 0.5expectation(e, Y₁), c), (v → min)),
    )
        @test says(
            () -> @update(q, Y=(M2, operator, replace)),
            "the constraint `c` is written with the operator `Y`",
        )
    end
    # a label is not an operator
    q = @pair((abs2(ψ₂(1)) ≤ 2, Y), (v → min))
    @test @update(q, Y=(M2, operator, replace)) isa quModel
end

@testset "interior times: the order is that of the constraints" begin
    q₀ = [1, 0]
    points(q) = [OCM.name(p) for p in OCM.interior_points(times(q))]
    values(q) = [OCM.time_value(p, nothing) for p in OCM.interior_points(times(q))]
    q = @def begin
        v ∈ R², variable
        t ∈ [0, 1], time
        ψ ∈ C², state
        u ∈ R, control
        Z = [1 0; 0 -1], operator
        ψ(0) == q₀
        ψ̇(t) == -im * u(t) * Z₁ * ψ(t)
        abs2(ψ₂(v₁)) ≤ 0.5, c
        abs2(ψ₂(v₂)) ≤ 0.5, d
        v₁ → min
    end
    r = @update q begin
        c, remove
        abs2(ψ₂(v₁)) ≤ 0.4, g
    end
    @test points(r) == ["v₂", "v₁"] && OCM.has_complete_definition(r)
    # replaced in another order
    q = @update q begin
        abs2(ψ₂(0.3)) ≤ 0.5, c, replace
        abs2(ψ₂(0.6)) ≤ 0.5, d, replace
    end
    @test points(q) == ["t₁", "t₂"] && values(q) == [0.3, 0.6]
    r = @update q begin
        abs2(ψ₂(0.9)) ≤ 0.4, g
        abs2(ψ₂(0.6)) ≤ 0.4, d, replace
        abs2(ψ₂(0.3)) ≤ 0.4, c, replace
    end
    @test points(r) == ["t₁", "t₂", "t₃"] && values(r) == [0.3, 0.6, 0.9]
    @test OCM.has_complete_definition(r)
    # a constraint that changes its kind goes to the end
    p = @update q (abs2(ψ₂(t)) ≤ 0.5, c, replace)
    r = @update p begin
        abs2(ψ₂(0.9)) ≤ 0.4, c, replace
        abs2(ψ₂(0.6)) ≤ 0.4, d, replace
    end
    @test constraint_labels(r) == [:d, :c]
    @test points(r) == ["t₁", "t₂"] && values(r) == [0.6, 0.9]
    @test [constraint(r, l).time for l in (:d, :c)] == ["t₁", "t₂"]
    @test OCM.has_complete_definition(r)
    # the type of the interval changes the values of the times
    pre = PreModel(q)
    time!(pre; t0=0.0f0, tf=1.0f0, replace=true)
    @update! pre (c, remove)
    @test [OCM.name(p) for p in OCM.interior_points(pre.times)] == ["t₂"]
    # declared again with a setter: a time of the user
    pre = PreModel(q)
    remove_constraint!(pre, :c)
    remove_time_point!(pre, "t₁")
    time_point!(pre, "t₁"; t=0.3)
    @update! pre (v₁ ≤ 3, w)
    @test "t₁" in [OCM.name(p) for p in OCM.interior_points(pre.times)]
end

@testset "a local name that is also that of the state" begin
    q₀, M3, fs = [1, 0], [1 0 0; 0 1 0; 0 0 1], [k -> [1.0, 0, 0]]
    q = @qubit C² (v₂ + sum(expectation(ψ(1), M3) for ψ in fs) ≤ 2, c)
    r = [0.0]
    OCM.block_function(constraint_block(q, :static))(r, [0.0, 3.0])
    @test r ≈ [4]
    e = [1, 0, 0, 0]
    @test says(() -> @pair((2expectation(ψ, M3))(1) → min), "the operator is 3 × 3")
end

@testset "interior times: names, and those moved with a setter" begin
    q₀ = [1, 0]
    q = @def begin
        w = (tf, t0, s) ∈ R³, variable
        t ∈ [0, 1], time
        ψ ∈ C², state
        u ∈ R, control
        Z = [1 0; 0 -1], operator
        ψ(0) == q₀
        ψ̇(t) == -im * u(t) * Z₁ * ψ(t)
        abs2(ψ₂(0.2)) ≤ 0.5, c
        abs2(ψ₂(0.3)) ≤ 0.5, c, replace
        abs2(ψ₂(0.6)) ≤ 0.5, d
        s → min
    end
    at(q) = [constraint(q, l).time for l in (:c, :d)]
    # no gap for the constraint that is replaced in the block
    @test at(q) == ["t₁", "t₂"] && OCM.has_complete_definition(q)
    # free times that cannot have the names of their components
    r = @update q begin
        abs2(ψ₂(tf)) ≤ 0.5, d, replace
        abs2(ψ₂(0.9)) ≤ 0.5, c, replace
    end
    @test at(r) == ["t₁", "t₂"] && OCM.has_complete_definition(r)
    p1, p2 = OCM.interior_points(times(r))
    @test OCM.time_value(p1, nothing) == 0.9 && OCM.time_index(p2) == 1
    # the statement still says 0.3
    pre = PreModel(q)
    time_point!(pre, "t₁"; t=0.4, replace=true)
    @test !OCM.has_complete_definition(build(pre))
    # a constraint can come before its time
    pre = PreModel(q)
    constraint!(pre, :point; equals=0, rg=1, time="later", label=:g)
    @update! pre (abs2(ψ₂(0.8)) ≤ 0.5, d, replace)
    time_point!(pre, "later"; t=0.9)
    @test constraint(build(pre), :g).time == "later" && at(pre) == ["t₁", "t₂"]
end

end # module

@testset "the functions are plain data" begin
    qu = @def begin
        t ∈ [0, 1], time
        ψ ∈ C², state
        u ∈ R, control
        (X, Y, Z) = spin_matrices, operators
        H = Z₁ + u(t) * X₁
        ψ(0) == [1, 0]
        ψ̇(t) == -im * H * ψ(t)
        u(t)^2 ≤ 4
        abs2(ψ₂(1)) + ∫(abs2(ψ₁(t)) + u(t)^2) → min
    end
    @test isbits(constraint_block(qu, :input).f!)
    @test isbits(lagrange(qu)) && isbits(mayer(qu))
end

@testset "the coefficients of the Hamiltonian are plain data" begin
    g = 0.5
    qu = @def begin
        v ∈ R, variable
        t ∈ [0, 1], time
        ψ ∈ C² ⊗ C², state
        u ∈ R⁴, control
        (X, Y, Z) = spin_matrices, operators
        ψ(0) == [1, 0, 0, 0]
        ψ̇(t) ==
        -im *
        (
            Z₁ * Z₂ +
            ∑(u[2a - 1](t) * X[a] + sin(u[2a](t)) * Y[a] for a in 1:2) +
            g * u₁(t) / v * Z₁ +
            t * v * Z₂
        ) *
        ψ(t)
        abs2(ψ₂(1)) → min
    end
    terms = hamiltonian_terms(qu)
    written = filter(h -> !(h.coefficient isa Real), terms)
    @test length(written) == 6
    u₀ = [0.1, 0.2, 0.3, 0.4]
    for h in written
        # the text is in the term: in the coefficient, it would prevent its use on a GPU
        @test isbits(h.coefficient) && h.text.product isa Symbol
        @test (@inferred h.coefficient(0.5, u₀, 2.0)) isa Float64
    end
    @test isnothing(only(setdiff(terms, written)).text)
    products = [string(h.text.product) for h in written]
    @test "u[3](t)" in products && "sin(u[2 * 2](t))" in products
    text = sprint(show, MIME("text/plain"), qu)
    @test all(p -> occursin(p, text), products)

    # the text follows the coefficient through the edits
    l = written[1].label
    pre = PreModel(qu)
    update_hamiltonian_term!(pre, l; matrix=[1 0; 0 -1])
    @test hamiltonian_term(pre, l).text == written[1].text
    @test hamiltonian_term(build(pre), l).text == written[1].text
    update_hamiltonian_term!(pre, l; coefficient=(t, u, v) -> u[2])
    @test isnothing(hamiltonian_term(pre, l).text)
    @test hamiltonian_terms(qu) == hamiltonian_terms(PreModel(qu))
    # a coefficient given to a setter has no text, and still knows its dimensions
    pre = PreModel(qu)
    h = only(filter(x -> !isnothing(x.text) && x.text.product === Symbol("u[3](t)"), terms))
    for x in hamiltonian_terms(pre)
        remove_hamiltonian_term!(pre, x.label)
    end
    hamiltonian_term!(pre, h.sites, h.matrix, h.coefficient; uses=h.uses)
    @test isempty(reasons(pre))
    control!(pre, 2; replace=true)
    @test only(reasons(pre)) ==
        "a coefficient of the Hamiltonian was written for a control of dimension 4, which now has dimension 2"
    # the message names the component, also in a denominator
    pre = PreModel(qu)
    control!(pre, 2; replace=true)
    variable!(pre, 2; replace=true)
    rs = reasons(pre)
    @test "`u[3](t)` was written for a control of dimension 4, which now has dimension 2" in
        rs
    @test "`v` was written for a variable of dimension 1, which now has dimension 2" in rs
end
