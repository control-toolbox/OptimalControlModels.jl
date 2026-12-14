using LinearAlgebra: I, kron, norm, qr
using Random: Random
using OptimalControlModels.Quantum:
    HamiltonianTerm, SchrodingerDynamics, QuantumState, embed

struct LambdaArgument <: OCM.AbstractArgument
    name::String
    components::Vector{String}
end
function Base.:(==)(a::LambdaArgument, b::LambdaArgument)
    return a.name == b.name && a.components == b.components
end
Base.hash(a::LambdaArgument, h::UInt) = hash(a.components, hash(a.name, h))
OCM.Arguments.parameter_dependence(::LambdaArgument) = WithParameter

const CNOT = [1 0 0 0; 0 1 0 0; 0 0 0 1; 0 0 1 0]
const SX, SY, SZ = spin_matrices(2)

infidelity(V) = (q0, qf, v) -> 1 - abs2(sum(conj.(V) .* qf)) / size(V, 2)^2
quantum_error(f) =
    try
        f()
        nothing
    catch e
        e
    end
reported(pre, text) = any(occursin(text, r) for r in reasons(pre))

# two spins, a gate
function two_spins(; ω=0.3, A=1.2, B=0.4, Ω=1.0, T=4.0)
    pre = PreModel()
    time!(pre; t0=0, tf=T)
    quantum_state!(pre, [2, 2], :propagator, "U")
    control!(pre, 2)
    initial_state!(pre, I)
    hamiltonian_term!(pre, 2, SZ, ω)
    hamiltonian_term!(pre, (1, 2), kron(SZ, SZ), A)
    hamiltonian_term!(pre, (1, 2), kron(SZ, SX), B)
    hamiltonian_term!(pre, 1, SX, (t, u, v) -> u[1]; uses=:control, label=:drive_x)
    hamiltonian_term!(pre, 1, SY, (t, u, v) -> u[2]; uses=:control, label=:drive_y)
    constraint!(
        pre,
        :path;
        f=(c, t, q, u, v) -> (c[1]=u[1]^2 + u[2]^2; nothing),
        ub=Ω^2,
        label=:disk,
    )
    constraint!(pre, :control; rg=1, lb=-1, ub=1, label=:box)
    objective!(pre, :min; mayer=infidelity(CNOT))
    time_dependence!(pre; autonomous=true)
    return pre
end

@testset "two spins: getters" begin
    qu = build(two_spins())
    @test qu isa quModel && qu isa AbstractModel && !(qu isa Model)
    @test @inferred(site_dimensions(qu)) == [2, 2]
    @test @inferred(site_count(qu)) == 2
    @test @inferred(state_dimension(qu)) == 4
    @test @inferred(state_count(qu)) == 4
    @test @inferred(state_shape(qu)) === :propagator
    @test @inferred(state_name(qu)) == "U"
    @test @inferred(state_components(qu)) == String[]
    @test @inferred(initial_state(qu)) == Matrix(I, 4, 4)
    @test @inferred(locality(qu)) == 2
    @test isempty(@inferred(operators(qu)))
    ts = @inferred hamiltonian_terms(qu)
    @test [t.label for t in ts] == [:term_1, :term_2, :term_3, :drive_x, :drive_y]
    @test [t.sites for t in ts] == [[2], [1, 2], [1, 2], [1], [1]]
    @test [is_drift(t) for t in ts] == [true, true, true, false, false]
    @test [is_constant(t) for t in ts] == [true, true, true, false, false]
    # a vector for the label of several terms: no other type
    T = eltype(ts)
    @test @inferred(Union{T,Vector{T}}, hamiltonian_term(qu, :drive_y)).matrix == SY
    @test hamiltonian_term(qu, "drive_y") === hamiltonian_term(qu, :drive_y)
    @test_throws PreconditionError hamiltonian_term(qu, :nope)
    # shared getters
    @test @inferred(control_dimension(qu)) == 2 && @inferred(variable_dimension(qu)) == 0
    @test @inferred(is_autonomous(qu)) && is_autonomous(typeof(qu))
    for f in
        (time_dependence, control_dependence, variable_dependence, parameter_dependence)
        @test f(typeof(qu)) === f(qu) && f(qu) isa Type
    end
    @test @inferred(has_control(qu)) && !has_variable(qu) && !has_parameter(qu)
    @test @inferred(final_time(qu)) == 4.0
    @test @inferred(dim_path_constraints_nl(qu)) == 1
    @test dim_constraints(qu, :control) == 1 && !has_constraints(qu, :state)
    @test constraint_labels(qu) == [:disk, :box]
    @test has_mayer_cost(qu) && criterion(qu) === :min
    @test mayer(qu)(nothing, ComplexF64.(CNOT), nothing) ≈ 0
    # those of a real state: no dynamics by rows, and no box
    @test_throws PreconditionError dynamics_parts(qu)
    @test dim_state_constraints_box(qu) == dim_constraints(qu, :state) == 0
    @test dimension(state_constraints_box(qu)) == 0
    @test typeof(state_constraints_box(qu)) == typeof(constraint_block(qu, :state))
    # the terms
    H = @inferred hamiltonian_matrix(qu, 0.0, [0.5, -0.7], nothing)
    Id = Matrix(I, 2, 2)
    @test H ≈
        0.3 * kron(Id, SZ) +
          1.2 * kron(SZ, SZ) +
          0.4 * kron(SZ, SX) +
          0.5 * kron(SX, Id) - 0.7 * kron(SY, Id)
    a = zeros(5)
    @test @inferred(hamiltonian_coefficients(qu)(a, 0.0, [0.5, -0.7], nothing)) === nothing
    @test a == [0.3, 1.2, 0.4, 0.5, -0.7]
    @test allocs(hamiltonian_coefficients(qu), a, 0.0, [0.5, -0.7], nothing) == 0
end

@testset "consumers" begin
    qu = build(two_spins())
    e = quantum_error(() -> check_supported(qu))
    @test e isa IncorrectArgument && occursin("SchrodingerDynamics", e.msg)
    @test isnothing(
        check_supported(
            qu;
            dynamics=(SchrodingerDynamics,),
            terms=(OCM.MayerTerm,),
            kinds=(:control, :path),
        ),
    )
end

@testset "round trip and editing" begin
    pre = two_spins()
    operator!(pre, (:X, :Y, :Z), spin_matrices)
    operator!(pre, :W, CNOT)
    qu = build(pre)
    qu2 = build(PreModel(qu))
    @test qu2 == qu && hash(qu2) == hash(qu) && qu2 isa quModel
    @test OCM.TestKit.check_round_trip(qu)
    @test qu != build(two_spins()) && qu != build(OCM.TestKit.problem(:goddard).pre)
    # the default initial value is the identity
    pre2 = PreModel(qu)
    remove_initial_state!(pre2)
    @test build(pre2) == qu && hash(build(pre2)) == hash(qu)
    # no mutable state is shared
    pre3 = copy(pre)
    pre3.parts[:operators].sources[:W][1, 1] = 5
    pre3.dynamics.terms[1].matrix[1, 1] = 5
    pre3.dynamics.terms[4].uses |> empty!
    @test build(pre) == qu && operators(pre)[:W] == CNOT
    operators(qu)[:W][1, 1] = 7
    @test operators(qu)[:W] == CNOT
    initial_state(qu)[1, 1] = 7
    @test initial_state(qu)[1, 1] == 1
    # editing a model
    qu4 = rebuild(qu) do p
        update_hamiltonian_term!(p, :term_1; coefficient=0.9)
        remove_hamiltonian_term!(p, :drive_y)
    end
    @test qu4 isa quModel && length(hamiltonian_terms(qu4)) == 4
    @test hamiltonian_term(qu4, :term_1).coefficient == 0.9
    @test hamiltonian_term(qu, :term_1).coefficient == 0.3
    @test constraint_labels(remove_constraint(qu, :disk)) == [:box]
    @test constraint_bounds(update_constraint(qu, :box; ub=2), :box) == ([-1.0], [2.0])
    @test dim_constraints(add_constraint(qu, :control; rg=2, ub=1), :control) == 2
    # the functions only
    seen = Any[]
    qu5 = OCM.map_functions(f -> (push!(seen, f); f), qu)
    @test length(seen) == 4 && qu5 == qu        # two coefficients, the cost, the constraint
    qu6 = OCM.map_functions(f -> (args...) -> 2 * f(args...), remove_constraint(qu, :disk))
    a = zeros(5)
    hamiltonian_coefficients(qu6)(a, 0.0, [0.5, -0.7], nothing)
    @test a == [0.3, 1.2, 0.4, 1.0, -1.4]
end

@testset "check_conventions" begin
    check = OCM.TestKit.check_conventions
    pre = two_spins()
    @test isempty(check(build(pre)))
    update_hamiltonian_term!(pre, :drive_x; coefficient=(t, u, v) -> im * u[1])
    update_hamiltonian_term!(pre, :drive_y; coefficient=(t, u, v) -> u[3])
    issues = [i.msg for i in check(build(pre))]
    @test issues[1] == "coefficient of the term :drive_x does not return a real number"
    @test length(issues) == 2 && occursin("the term :drive_y threw", issues[2])
    # an argument used and not given; u[1] - u[2] is zero at the sample point
    for (a, uses, k) in (
        ((t, u, v) -> u[1] - u[2], (), :control),
        ((t, u, v) -> u[1] + t, :control, :time),
        ((t, u, v) -> (u[1] - u[2]) * (1 + t), :control, :time),
        ((t, u, v) -> t < 2 ? 1.0 : -1.0, (), :time),
        ((t, u, v) -> [1.0, 2.0][Int(2t)], (), :time),              # throws elsewhere
        ((t, u, v) -> u[1], :control, nothing),
        ((t, u, v) -> u[1], nothing, nothing),                      # by default, everything
        ((t, u, v) -> 2.0, :control, nothing),
        ((t, u, v) -> (u[1] + t) - t, :control, nothing),           # to rounding
        ((t, u, v) -> u[1] == 0.5 ? 1.0 : error("undefined"), :control, nothing),
    )
        pre = two_spins()
        update_hamiltonian_term!(pre, :drive_x; coefficient=a, uses)
        issues = check(build(pre))
        if isnothing(k)
            @test isempty(issues)
        else
            @test only(issues).msg ==
                "coefficient of the term :drive_x depends on :$k, which is not in its uses"
        end
    end
end

@testset "reading a pre-model" begin
    pre = PreModel()
    @test isnothing(site_dimensions(pre)) && isnothing(state_shape(pre))
    @test isnothing(site_count(pre)) && isnothing(state_count(pre))
    @test isnothing(initial_state(pre)) && isempty(operators(pre))
    @test isempty(hamiltonian_terms(pre)) && isnothing(hamiltonian_term(pre, :a))
    pre = two_spins()
    @test site_dimensions(pre) == [2, 2] && state_shape(pre) === :propagator
    @test site_count(pre) == 2 && state_count(pre) == 4 && state_dimension(pre) == 4
    @test initial_state(pre) == Matrix(I, 4, 4)
    @test length(hamiltonian_terms(pre)) == 5
    @test hamiltonian_term(pre, "drive_x").uses == Set([:control])
end

# a random problem: sites, terms on 1, 2 and 3 sites in any order
hermitian(rng, n) = (M=randn(rng, ComplexF64, n, n); M + M')
function random_problem(rng, dims, shape, site_sets)
    pre = PreModel()
    time!(pre; t0=0, tf=1)
    variable!(pre, 2)
    control!(pre, 1)
    quantum_state!(pre, dims, shape)
    n = prod(dims)
    shape === :propagator ||
        initial_state!(pre, shape === :state ? [1; zeros(n - 1)] : Matrix(I, n, shape))
    H = []
    for (k, s) in enumerate(site_sets)
        M = hermitian(rng, prod(dims[collect(s)]))
        c = randn(rng)
        a = isodd(k) ? c : (t, u, v) -> c * cos(t) * u + v[2]
        hamiltonian_term!(pre, s, M, a)
        push!(H, (a, embed(M, s, 1:length(dims), dims)))
    end
    objective!(pre, :min; mayer=(q0, qf, v) -> real(qf[1]))
    time_dependence!(pre; autonomous=false)
    value(a::Number, args...) = a
    value(a, args...) = a(args...)
    return build(pre), (args...) -> sum(value(a, args...) * M for (a, M) in H)
end

@testset "dynamics: dims $dims, shape $shape" for dims in ([2], [2, 3, 2], [3, 1, 2, 4]),
    shape in (:propagator, :state, 1, 3)

    rng = Random.MersenneTwister(1)
    p = length(dims)
    sets = p == 1 ? [1, (1,)] : [1, p, (2, 1), (1, 3), (3, 1, 2), [3, 2]]
    qu, H = random_problem(rng, dims, shape === 3 && p == 1 ? 2 : shape, sets)
    t, u, v = 0.3, -0.8, [0.2, 0.7]
    q = randn(rng, ComplexF64, size(initial_state(qu)))
    dq = fill(ComplexF64(NaN), size(q))
    f! = dynamics(qu)
    @test @inferred(f!(dq, t, q, u, v)) === nothing
    @test hamiltonian_matrix(qu, t, u, v) ≈ H(t, u, v)
    @test dq ≈ -im * H(t, u, v) * q
    @test allocs(f!, dq, t, q, u, v) == 0
    @test locality(qu) == min(p, 3)
    @test all(issorted(term.sites) for term in hamiltonian_terms(qu))
    @test is_lazy_size_error(() -> f!(dq, t, q[1:(end - 1), :], u, v))
end

@testset "explicit time, and what a function uses" begin
    function pre_time(; autonomous, uses...)
        pre = PreModel()
        time!(pre; t0=0, tf=1)
        quantum_state!(pre, (2,), :propagator)
        hamiltonian_term!(pre, 1, SX, (t, u, v) -> cos(3t) * u; label=:a, uses...)
        hamiltonian_term!(pre, 1, SZ, (t, u, v) -> sin(t); uses=[:time], label=:b)
        hamiltonian_term!(pre, 1, SY, (t, u, v) -> v; uses=(:variable,), label=:c)
        control!(pre, 1)            # after the terms: resolved by `build`
        variable!(pre, 1)
        objective!(pre, :min; lagrange=(t, q, u, v) -> u^2)
        time_dependence!(pre; autonomous)
        return pre
    end
    qu = build(pre_time(; autonomous=false))
    @test !is_autonomous(qu) && has_lagrange_cost(qu)
    @test hamiltonian_term(qu, :a).uses == Set([:time, :control, :variable])
    b, c = hamiltonian_term(qu, :b), hamiltonian_term(qu, :c)
    @test is_drift(b) && !is_constant(b) && is_drift(c) && is_constant(c)
    a = zeros(3)
    hamiltonian_coefficients(qu)(a, 0.5, 2.0, 7.0)
    @test a == [2cos(1.5), sin(0.5), 7]
    @test allocs(hamiltonian_coefficients(qu), a, 0.5, 2.0, 7.0) == 0
    @test build(PreModel(qu)) == qu
    # not given: resolved again after an edit
    @test isnothing(hamiltonian_term(PreModel(qu), :a).uses)
    qu2 = rebuild(qu) do pre
        remove_hamiltonian_term!(pre, :c)
        remove_variable!(pre)
    end
    @test hamiltonian_term(qu2, :a).uses == Set([:time, :control])
    # the time in an autonomous problem
    pre = pre_time(; autonomous=true)
    @test reported(pre, "the term :b uses the time, and the problem is declared autonomous")
    remove_hamiltonian_term!(pre, :b)
    @test hamiltonian_term(build(pre), :a).uses == Set([:control, :variable])
    # an argument that does not exist
    for k in (:λ, :state)
        pre = pre_time(; autonomous=false, uses=k)
        @test reported(pre, "the term :a uses :$k, which is not an argument")
        @test_throws InconsistentModel build(pre)
    end
    pre = pre_time(; autonomous=false)
    remove_variable!(pre)
    @test reported(pre, "the term :c uses :variable")
end

@testset "parameter" begin
    pre = PreModel()
    time!(pre; t0=0, tf=1)
    quantum_state!(pre, [2, 2], :state)
    initial_state!(pre, basis_state([2, 2], (0, 1)))
    control!(pre, 1)
    argument!(pre, :λ, LambdaArgument("λ", ["λ"]))
    hamiltonian_term!(pre, 1, SX, (t, u, v, λ) -> λ * u)
    hamiltonian_term!(pre, 2, SZ, (t, u, v, λ) -> λ; uses=:λ)
    constraint!(pre, :boundary; f=(b, q0, qf, v, λ) -> (b[1]=λ; nothing), ub=1)
    objective!(pre, :min; mayer=(q0, qf, v, λ) -> λ * abs2(qf[1]))
    time_dependence!(pre; autonomous=true)
    qu = build(pre)
    @test has_parameter(qu) && build(PreModel(qu)) == qu
    @test [t.uses for t in hamiltonian_terms(qu)] == [Set([:control, :λ]), Set([:λ])]
    @test is_constant(hamiltonian_terms(qu)[2])
    args = (0.0, 0.5, nothing, 3.0)
    a = zeros(2)
    hamiltonian_coefficients(qu)(a, args...)
    @test a == [1.5, 3.0] && allocs(hamiltonian_coefficients(qu), a, args...) == 0
    q = initial_state(qu)
    dq = similar(q)
    dynamics(qu)(dq, 0.0, q, 0.5, nothing, 3.0)
    @test dq ≈ -im * hamiltonian_matrix(qu, args...) * q
    @test allocs(dynamics(qu), dq, 0.0, q, 0.5, nothing, 3.0) == 0
end

@testset "state" begin
    pre = PreModel()
    for bad in (2, "ab", [2.5], [], [2, 0], [2, -1], fill(2, 64))
        @test_throws IncorrectArgument quantum_state!(pre, bad, :state)
    end
    for bad in (:matrix, 0, -1, 2.0, true, "state")
        @test_throws IncorrectArgument quantum_state!(pre, [2], bad)
    end
    @test_throws IncorrectArgument quantum_state!(pre, [2], :state, "")
    @test_throws IncorrectArgument quantum_state!(pre, [2], :state, "ψ", ["a"])
    @test_throws IncorrectArgument quantum_state!(pre, [2], :state, "ψ", "ab")
    @test_throws IncorrectArgument quantum_state!(pre, [2], :state, "ψ", ["a", "a"])
    @test_throws IncorrectArgument quantum_state!(pre, [2], :propagator, "U", ["a", "b"])
    @test !OCM.is_declared(pre, :state)
    # once, whatever the setter
    quantum_state!(pre, [2], :state, "ψ", ["a", "b"])
    @test OCM.components(state(pre)) == ["a", "b"]
    @test_throws PreconditionError quantum_state!(pre, [2], :state)
    @test_throws PreconditionError state!(pre, 2)
    state!(pre, 2; replace=true)
    @test_throws PreconditionError quantum_state!(pre, [2], :state)
    quantum_state!(pre, [2, 3], :state, "ψ"; replace=true)
    @test OCM.components(state(pre)) == ["ψ₁", "ψ₂", "ψ₃", "ψ₄", "ψ₅", "ψ₆"]
    # the default names are recognised, not stored
    a = QuantumState{:state}("q", fill(2, 40), 1, nothing)
    @test OCM.Quantum.component_index(a, "q₁₂") == 12
    @test OCM.Quantum.component_index(a, "q" * OCM.Arguments.subscript(2^40)) == 2^40
    for nm in ("q", "q₀", "q₀₁", "q1", "p₁", "q" * OCM.Arguments.subscript(2^40 + 1))
        @test isnothing(OCM.Quantum.component_index(a, nm))
    end
    @test OCM.argument_names(a) == ["q"]
    # they are taken
    @test_throws IncorrectArgument control!(pre, 1, "ψ₆")
    @test_throws IncorrectArgument variable!(pre, 2, "v", ["ψ₁", "w"])
    control!(pre, 1, "ψ₇")
    @test_throws IncorrectArgument quantum_state!(pre, [7], :state, "ψ"; replace=true)
    quantum_state!(pre, [7], :propagator, "ψ"; replace=true)       # no names
    # given or by default, the same state
    b = PreModel()
    quantum_state!(b, [2], :state, "q", ["q₁", "q₂"])
    c = PreModel()
    quantum_state!(c, [2], :state)
    @test state(b) == state(c) && hash(state(b)) == hash(state(c))
    quantum_state!(c, [2], 1; replace=true)
    @test state(b) != state(c) && OCM.Quantum.state_size(state(c)) == (2, 1)
    # one entry: an array
    quantum_state!(c, [1], :state; replace=true)
    @test OCM.components(state(c)) == ["q₁"] && OCM.Quantum.state_size(state(c)) == (1,)
end

@testset "initial value" begin
    pre = PreModel()
    @test_throws PreconditionError initial_state!(pre, I)
    state!(pre, 2)
    @test_throws PreconditionError initial_state!(pre, I)
    quantum_state!(pre, [2, 2], 2; replace=true)
    @test_throws IncorrectArgument initial_state!(pre, I)
    @test_throws IncorrectArgument initial_state!(pre, [1, 0, 0, 0])
    @test_throws IncorrectArgument initial_state!(pre, [1 0; 0 1; 0 0; 0 1])
    @test_throws IncorrectArgument initial_state!(pre, [1 0; 0 NaN; 0 0; 0 0])
    @test_throws IncorrectArgument initial_state!(pre, "e")
    # not orthogonal
    E = [1 1 / √2; 0 1 / √2; 0 0; 0 0]
    initial_state!(pre, E)
    @test_throws PreconditionError initial_state!(pre, E)
    E[1, 1] = 5
    @test initial_state(pre)[1, 1] == 1
    # required for states
    qu_pre = two_spins()
    quantum_state!(qu_pre, [2, 2], :state; replace=true)
    @test reported(qu_pre, "the initial state is the identity, and the state is a vector")
    @test initial_state(qu_pre) === I
    remove_initial_state!(qu_pre)
    @test reported(qu_pre, "the initial state is not declared")
    initial_state!(qu_pre, basis_state([2, 2], (0, 0)))
    @test @inferred(initial_state(build(qu_pre))) == [1, 0, 0, 0]
    # a factor, and the type of the numbers
    quantum_state!(pre, [2], :propagator; replace=true)
    @test_throws IncorrectArgument initial_state!(pre, 2I; replace=true)
    Q = Matrix(qr(randn(Random.MersenneTwister(2), ComplexF64, 2, 2)).Q)
    initial_state!(pre, Q; replace=true)
    initial_state!(pre, ComplexF32.(Q); replace=true)
    @test eltype(initial_state(pre)) === ComplexF32
end

@testset "operators" begin
    pre = PreModel()
    @test_throws PreconditionError operator!(pre, :X, SX)
    quantum_state!(pre, [3, 2, 2], :propagator, "U")
    operator!(pre, :a, ladder_matrix)
    operator!(pre, (:X, "Y", :Z), spin_matrices)
    @test collect(keys(operators(pre))) == [:a, :X, :Y, :Z]
    @test operators(pre)[:Z](3) == spin_matrices(3)[3]
    for bad in (Symbol("Z1"), "Z₁", "Z²", "", "U")
        @test_throws IncorrectArgument operator!(pre, bad, SX)
    end
    for bad in (1, "a", [1, 2], zeros(2, 3), nothing, (SX, SY))
        @test_throws IncorrectArgument operator!(pre, :W, bad)
    end
    @test_throws IncorrectArgument operator!(pre, (:P, :Q), SX)
    @test_throws IncorrectArgument operator!(pre, (:P, :P), spin_matrices)
    @test_throws IncorrectArgument operator!(pre, (), spin_matrices)
    @test_throws PreconditionError operator!(pre, :X, SX)
    @test_throws PreconditionError operator!(pre, (:P, :X), spin_matrices)
    @test !haskey(operators(pre), :P)
    @test_throws IncorrectArgument control!(pre, 1, "X")
    operator!(pre, :X, SX; replace=true)
    @test operators(pre)[:X] == SX
    remove_operator!(pre, "X")
    @test_throws PreconditionError remove_operator!(pre, :X)
    control!(pre, 1, "X")
    # a matrix that fits some sites: 3, 2, 6, 4, 12
    for n in (3, 2, 6, 4, 12)
        operator!(pre, :W, zeros(n, n); replace=true)
        @test !reported(pre, "the operator W")
    end
    for n in (1, 5, 8, 9, 24)
        operator!(pre, :W, zeros(n, n); replace=true)
        @test reported(pre, "the operator W is $n × $n, and fits no set of sites")
    end
end

@testset "terms" begin
    pre = PreModel()
    @test_throws PreconditionError hamiltonian_term!(pre, 1, SX, 1)
    quantum_state!(pre, [3, 2], :propagator)
    @test_throws IncorrectArgument hamiltonian_term!(pre, 3, SX, 1)
    @test_throws IncorrectArgument hamiltonian_term!(pre, (2, 2), kron(SX, SX), 1)
    @test_throws IncorrectArgument hamiltonian_term!(pre, (), SX, 1)
    @test_throws IncorrectArgument hamiltonian_term!(pre, 1.0, SX, 1)
    @test_throws IncorrectArgument hamiltonian_term!(pre, 1, SX, 1)         # 2 × 2
    @test_throws IncorrectArgument hamiltonian_term!(pre, 2, "X", 1)
    @test_throws IncorrectArgument hamiltonian_term!(pre, 2, [NaN 0; 0 1], 1)
    e = quantum_error(() -> hamiltonian_term!(pre, 2, ladder_matrix(2), 1))
    @test e isa IncorrectArgument && occursin("site 2 is not Hermitian", e.msg)
    for a in (NaN, Inf, 1im, "a", :a, nothing, [1])
        @test_throws IncorrectArgument hamiltonian_term!(pre, 2, SX, a)
    end
    @test_throws IncorrectArgument hamiltonian_term!(pre, 2, SX, 1; uses=:control)
    @test_throws IncorrectArgument hamiltonian_term!(pre, 2, SX, cos; uses=1)
    @test_throws IncorrectArgument hamiltonian_term!(pre, 2, SX, cos; uses=["time"])
    @test_throws IncorrectArgument hamiltonian_term!(pre, 2, SX, 1; label="")
    @test !OCM.is_declared(pre, :dynamics)
    # sites in any order
    S3 = spin_matrices(3)
    hamiltonian_term!(pre, (2, 1), kron(SX, S3[3]), 2)
    t = only(hamiltonian_terms(pre))
    @test t.sites == [1, 2] && t.matrix == kron(S3[3], SX) && t.coefficient === 2.0
    # Hermitian to rounding, then exactly
    M = [1 1im; -1im 0] + 1e-15 * [0 1; 0 0]
    hamiltonian_term!(pre, 2, M, 1)
    M2 = hamiltonian_term(pre, :term_2).matrix
    @test M2 == M2' && M2 ≈ M
    # labels
    @test_throws PreconditionError hamiltonian_term!(pre, 2, SX, 1; label=:term_1)
    @test_throws IncorrectArgument hamiltonian_term!(pre, 2, SX, 1; replace=true)
    hamiltonian_term!(pre, 2, SY, 1; label=:term_1, replace=true)
    hamiltonian_term!(pre, 2, SZ, 1; label="b", replace=true)
    @test [t.label for t in hamiltonian_terms(pre)] == [:term_1, :term_2, :b]
    @test hamiltonian_terms(pre)[1].matrix == SY
    # update and remove
    f, g = (t, u, v) -> u, (t, u, v) -> t
    update_hamiltonian_term!(pre, :b; matrix=SX)
    @test hamiltonian_term(pre, :b).matrix == SX &&
        hamiltonian_term(pre, :b).coefficient == 1
    update_hamiltonian_term!(pre, :b; coefficient=f, uses=:control)
    @test hamiltonian_term(pre, :b).uses == Set([:control])
    update_hamiltonian_term!(pre, :b; uses=(:control, :time))
    @test hamiltonian_term(pre, :b).coefficient === f
    update_hamiltonian_term!(pre, :b; coefficient=g)
    @test isnothing(hamiltonian_term(pre, :b).uses)
    update_hamiltonian_term!(pre, "b"; coefficient=3)
    @test isempty(hamiltonian_term(pre, :b).uses)
    @test_throws IncorrectArgument update_hamiltonian_term!(pre, :b; matrix=kron(SX, SX))
    @test_throws IncorrectArgument update_hamiltonian_term!(pre, :b; uses=:time)
    @test_throws PreconditionError update_hamiltonian_term!(pre, :c; coefficient=1)
    @test_throws IncorrectArgument update_hamiltonian_term!(pre, :b; sites=2)
    # several sites: the order of the new matrix is required, the sites are stored sorted
    Q = PreModel()
    quantum_state!(Q, [2, 2], :propagator)
    hamiltonian_term!(Q, (2, 1), kron(SZ, SX), 1; label=:zx)
    for (s, M) in ((2, 1) => kron(SZ, SX), (1, 2) => kron(SX, SZ))
        update_hamiltonian_term!(Q, :zx; sites=s, matrix=M)
        @test hamiltonian_term(Q, :zx).sites == [1, 2]
        @test hamiltonian_term(Q, :zx).matrix == kron(SX, SZ)
    end
    @test_throws "the order of the new matrix is not given" update_hamiltonian_term!(
        Q, :zx; matrix=kron(SZ, SX)
    )
    @test_throws "not (1)" update_hamiltonian_term!(Q, :zx; sites=1, matrix=SX)
    @test_throws PreconditionError remove_hamiltonian_term!(pre, :c)
    foreach(l -> remove_hamiltonian_term!(pre, l), (:b, :term_1, "term_2"))
    @test !OCM.is_declared(pre, :dynamics)
    @test any(i -> i.suggestion == "call hamiltonian_term!", validate(pre))
end

@testset "terms of a local operator" begin
    dims = [2, 2, 2]
    X, Y, Z = OCM.Quantum.operator_families(dims, spin_matrices, 3)
    labels(pre) = [t.label for t in hamiltonian_terms(pre)]
    pre = PreModel()
    quantum_state!(pre, dims, :propagator)
    # one term for X₁X₂ + Y₁Y₂, two with another set of sites
    hamiltonian_term!(pre, X[1] * X[2] + Y[1] * Y[2], 2; label=:a)
    hamiltonian_term!(pre, X[1] * X[2] + Z[3], 3; label=:b)
    hamiltonian_term!(pre, Z[1] + Z[2] + 0 * Z[3], 4)
    @test labels(pre) == [:a, :b_1, :b_2, :term_1, :term_2]
    @test hamiltonian_term(pre, :a).matrix ≈ kron(SX, SX) + kron(SY, SY)
    @test all(t -> t.coefficient == 4, hamiltonian_terms(pre)[4:5])
    # replaced together, at the same place
    hamiltonian_term!(pre, Z[1] + Z[2] + Z[3], 5; label=:b, replace=true)
    @test labels(pre) == [:a, :b_1, :b_2, :b_3, :term_1, :term_2]
    hamiltonian_term!(pre, Z[1], 5; label=:b, replace=true)
    @test labels(pre) == [:a, :b, :term_1, :term_2]
    # the identity goes to the first other part
    hamiltonian_term!(pre, (1 - Z[2]) / 2 + X[1], 1; label=:c)
    @test hamiltonian_term(pre, :c_1).matrix ≈ (I - SZ) / 2
    @test hamiltonian_term(pre, :c_2).matrix ≈ SX
    before = labels(pre)
    @test_throws IncorrectArgument hamiltonian_term!(pre, 0 * Z[1] + 2, 1)
    @test_throws IncorrectArgument hamiltonian_term!(pre, 0 * Z[1], 1)
    @test_throws IncorrectArgument hamiltonian_term!(pre, X[1] + im * Z[2], 1)
    @test_throws IncorrectArgument hamiltonian_term!(pre, Z[1] + im, 1)
    @test_throws IncorrectArgument hamiltonian_term!(
        pre, OCM.Quantum.LocalOperator([2, 2], 1, SX), 1
    )
    @test_throws PreconditionError hamiltonian_term!(pre, X[1] + X[2], 1; label=:c)
    @test labels(pre) == before
end

@testset "terms replaced, one by one or together" begin
    dims = [2, 2]
    _, _, Z = OCM.Quantum.operator_families(dims, spin_matrices, 3)
    labels(pre) = [t.label for t in hamiltonian_terms(pre)]
    function fresh()
        pre = PreModel()
        quantum_state!(pre, dims, :propagator)
        return pre
    end
    # the terms of an operator, by a matrix on sites
    pre = fresh()
    hamiltonian_term!(pre, 1, SX, 1; label=:first)
    hamiltonian_term!(pre, Z[1] + Z[2], 1; label=:d)
    hamiltonian_term!(pre, 1, SX, 1; label=:last)
    pre = copy(pre)                 # what is replaced is kept by a copy
    hamiltonian_term!(pre, 1, SZ, 1; label=:d, replace=true)
    @test labels(pre) == [:first, :d, :last]
    hamiltonian_term!(pre, Z[1] + Z[2], 1; label=:d, replace=true)
    @test labels(pre) == [:first, :d_1, :d_2, :last]
    hamiltonian_term!(pre, 1, SY, 1; label=:d_1, replace=true)      # one of them
    @test labels(pre) == [:first, :d_1, :d_2, :last]
    # terms declared apart are not those of an operator
    pre = fresh()
    foreach(_ -> hamiltonian_term!(pre, 1, SX, 1), 1:2)
    foreach(l -> hamiltonian_term!(pre, 1, SX, 1; label=l), (:drive_1, :drive_2))
    hamiltonian_term!(pre, Z[1], 1; label=:term, replace=true)
    hamiltonian_term!(pre, Z[1], 1; label=:drive, replace=true)
    @test labels(pre) == [:term_1, :term_2, :drive_1, :drive_2, :term, :drive]
    # parts that cancel up to rounding
    L = OCM.Quantum.LocalOperator(dims, 1, ladder_matrix(2))
    pre = fresh()
    hamiltonian_term!(pre, 0.1L + 0.2L - 0.3L + Z[2], 1)
    @test only(hamiltonian_terms(pre)).sites == [2]
    # many terms without labels
    pre = fresh()
    @test (@elapsed foreach(_ -> hamiltonian_term!(pre, 1, SX, 1), 1:1000)) < 20
    @test last(labels(pre)) === :term_1000
end

@testset "equality and hash" begin
    same(a, b) = a == b && hash(a) == hash(b)
    function with(E, M)
        pre = two_spins()
        initial_state!(pre, E; replace=true)
        update_hamiltonian_term!(pre, :term_1; matrix=M)
        return build(pre)
    end
    @test same(with(I, -SZ), with(I, [-0.5 0; 0 0.5]))
    E = Matrix{Float64}(I, 4, 4)
    @test same(with(E, SZ), with(-(-E), SZ))
    @test same(with(E, SZ), with(I, SZ)) && with(I, SZ) != with(I, SX)
    @test with(E[:, [2, 1, 3, 4]], SZ) != with(I, SZ)
end

@testset "values are real" begin
    pre = two_spins()
    f = (c, t, q, u, v) -> (c[1]=abs2(q[1]); nothing)
    constraint!(pre, :path; f, ub=1, label=:pop)
    b = (c, q0, qf, v) -> (c.=abs2.(qf[1:2]); nothing)
    constraint!(pre, :boundary; f=b, ub=[1, 1], label=:ends)
    qu = build(pre)
    q = initial_state(qu)
    @test @inferred(constraint_function(qu, :pop)(0.0, q, [0.1, 0.2], nothing)) === 1.0
    @test constraint_function(qu, :ends)(q, q, nothing) isa Vector{Float64}
    @test constraint_function(qu, :box)(0.0, q, [0.1, 0.2], nothing) == 0.1
    update_hamiltonian_term!(pre, :drive_x; coefficient=(t, u, v) -> im * u[1])
    qu = build(pre)
    u = [1.0, 0.0]
    @test_throws IncorrectArgument dynamics(qu)(similar(q), 0.0, q, u, nothing)
    @test_throws IncorrectArgument hamiltonian_coefficients(qu)(zeros(5), 0.0, u, nothing)
end

@testset "real and quantum parts together" begin
    f! = (dx, t, x, u, v) -> nothing
    # the setters refuse what they can see
    pre = two_spins()
    for d in (
        () -> dynamics!(pre, f!; replace=true),
        () -> dynamics!(pre, 1:2, f!; replace=true),
        () -> dynamics!(pre, OCM.FullDynamics(f!); replace=true),
    )
        @test quantum_error(d) isa PreconditionError
    end
    @test_throws IncorrectArgument constraint!(pre, :state; rg=1, lb=0)
    # `build` sees the rest
    state!(pre, 2; replace=true)
    operator!_error = quantum_error(() -> operator!(pre, :X, SX))
    @test operator!_error isa PreconditionError
    @test reported(pre, "the Hamiltonian has terms, and the state is real")
    @test reported(pre, "an initial state is declared with initial_state!")
    remove_initial_state!(pre)
    @test !reported(pre, "initial state") && isnothing(initial_state(pre))
    @test_throws PreconditionError remove_initial_state!(pre)
    pre = two_spins()
    operator!(pre, :X, SX)
    state!(pre, 2; replace=true)
    dynamics!(pre, f!; replace=true)
    @test reported(pre, "operators are declared (X), and the state is real")
    constraint!(pre, :state; lb=[0, 0], label=:positive)
    quantum_state!(pre, [2, 2], :propagator, "U"; replace=true)
    @test reported(pre, "the dynamics is given by dynamics! (FullDynamics)")
    @test reported(pre, "box constraints :positive: an entry of a quantum state is complex")
    @test_throws PreconditionError hamiltonian_term!(pre, 1, SX, 1)
    hamiltonian_term!(pre, 1, SX, 1; replace=true)
    remove_constraint!(pre, :positive)
    @test build(pre) isa quModel
    # the sites have changed
    pre = two_spins()
    quantum_state!(pre, [3], :propagator, "U"; replace=true)
    @test reported(pre, "the term :term_1 is on site 2, and the problem has 1 sites")
    @test reported(pre, "the matrix of the term :drive_x is 2 × 2")
    # terms given as objects
    pre = two_spins()
    dynamics!(pre, SchrodingerDynamics(HamiltonianTerm[]); replace=true)
    @test reported(pre, "the Hamiltonian has no term")
    # extension arguments: the keys of the new parts are reserved
    λ = LambdaArgument("λ", ["λ"])
    @test_throws IncorrectArgument argument!(pre, :operators, λ)
    # with a quantum state only
    pre = PreModel()
    state!(pre, 2)
    argument!(pre, :operators, λ)
    remove_argument!(pre, :operators)
    argument!(pre, :initial_state, λ)
    @test_throws "the key :initial_state" quantum_state!(pre, [2], :state; replace=true)
    # the vector of the coefficients, and the label of a term
    qu = build(two_spins())
    coefs = hamiltonian_coefficients(qu)
    @test is_lazy_size_error(() -> coefs([0.0], 0.0, [0.0, 0.0], nothing))
    @test_throws IncorrectArgument hamiltonian_term(qu, 1)
end

@testset "number types" begin
    pre = PreModel()
    time!(pre; t0=0.0f0, tf=1.0f0)
    quantum_state!(pre, [2], :state)
    initial_state!(pre, ComplexF32[1, 0])
    X, _, Z = spin_matrices(Float32, 2)
    hamiltonian_term!(pre, 1, X, 0.5f0)
    hamiltonian_term!(pre, 1, Z, (t, u, v) -> t)
    objective!(pre, :min; mayer=(q0, qf, v) -> real(qf[1]))
    time_dependence!(pre; autonomous=false)
    qu = build(pre)
    @test hamiltonian_terms(qu) isa Vector{HamiltonianTerm{Float32}}
    @test @inferred(hamiltonian_matrix(qu, 1.0f0, nothing, nothing)) isa Matrix{ComplexF32}
    update_hamiltonian_term!(pre, :term_1; coefficient=big"0.1")
    @test hamiltonian_matrix(build(pre), 1.0f0, nothing, nothing)[1, 2] == big"0.05"
end

@testset "large spaces" begin
    # the matrices of the whole space are not formed
    p = 30
    pre = PreModel()
    time!(pre; t0=0, tf=1)
    quantum_state!(pre, fill(2, p), :propagator)
    control!(pre, p)
    ZZ = kron(SZ, SZ)
    for a in 1:(p - 1)
        hamiltonian_term!(pre, (a, a + 1), ZZ, 1.0)
    end
    for a in 1:p
        hamiltonian_term!(pre, a, SX, (t, u, v) -> u[a]; uses=:control)
    end
    objective!(pre, :min; mayer=(q0, qf, v) -> 0.0)
    time_dependence!(pre; autonomous=true)
    qu = build(pre)
    @test qu == build(pre) && hash(qu) == hash(build(pre))
    @test state_dimension(qu) == 2^p && length(hamiltonian_coefficients(qu).groups) == 2
    a = zeros(2p - 1)
    u = collect(1.0:p)
    hamiltonian_coefficients(qu)(a, 0.0, u, nothing)
    @test a == [ones(p - 1); u] &&
        allocs(hamiltonian_coefficients(qu), a, 0.0, u, nothing) == 0
    # nor are the names of the entries listed
    @test dim_constraints((@update qu u₁(t) ≤ 1), :control) == 1
end

@testset "display" begin
    qu = build(two_spins())
    s = sprint(show, MIME"text/plain"(), qu)
    @test startswith(s, "Quantum optimal control problem (autonomous)")
    @test occursin("U(t) ∈ L(C² ⊗ C²)", s) && occursin("5 terms in H (3 drift)", s)
    @test sprint(show, qu) == "quModel(n = 4, m = 2, q = 0, 2 constraints)"
    @test occursin("L(C² ⊗ C²)", sprint(show, MIME"text/plain"(), two_spins()))
    @test sprint(show, hamiltonian_term(qu, :term_2)) ==
        "HamiltonianTerm(:term_2, on sites (1, 2))"
    pre = PreModel()
    quantum_state!(pre, [2], :state)
    s = sprint(show, MIME"text/plain"(), pre)
    @test occursin("hamiltonian_term!", s) && !occursin("dynamics!", s)
    @test endswith(s, "initial_state!")
    for x in
        (state(qu), dynamics(qu), hamiltonian_coefficients(qu), dynamics_declaration(qu))
        @test length(sprint(show, x)) < 60
    end
end

@testset "values that can never be used are refused" begin
    pre = PreModel()
    quantum_state!(pre, [2], :state)
    for nm in (:im, :I, :∑, :sum, :end, :for, Symbol("true"), :_, Symbol("a b"))
        @test_throws "cannot have the name" operator!(pre, nm, [0 1; 1 0])
    end
    @test_throws "a function `a(t, u, v)`" hamiltonian_term!(pre, 1, [0 1; 1 0], "a")
end

@testset "a coefficient that is not a number" begin
    qu = build(OptimalControlModels.Quantum.QuantumTestKit.problem(:two_spin_gate).pre)
    pre = PreModel(qu)
    hamiltonian_term!(pre, 1, [0 1; 1 0], (t, u, v) -> u; uses=:control)
    a = zeros(length(hamiltonian_terms(pre)))
    @test_throws "of dimension 1 is a number" hamiltonian_coefficients(build(pre))(
        a, 0.0, [1.0, 2.0], nothing
    )
end

@testset "calls from several tasks" begin
    qu = build(OptimalControlModels.Quantum.QuantumTestKit.problem(:spin_chain).pre)
    f! = dynamics(qu)
    value(k) = (
        dq=zeros(ComplexF64, 16);
        f!(dq, k / 10, initial_state(qu), fill(k, 4), nothing);
        dq
    )
    tasks = [Threads.@spawn(value($k)) for k in 1:20]
    @test fetch.(tasks) == value.(1:20)
end

@testset "the label of the terms of a local operator" begin
    L = OptimalControlModels.Quantum.LocalOperator
    ZZ = L([2, 2, 2], (1, 2), kron(SZ, SZ)) + L([2, 2, 2], (2, 3), kron(SZ, SZ))
    function chain()
        pre = PreModel()
        time!(pre; t0=0, tf=1.0)
        quantum_state!(pre, [2, 2, 2], :propagator, "U")
        control!(pre, 1)
        hamiltonian_term!(pre, 1, SX, 2.0; label=:x)
        hamiltonian_term!(pre, ZZ, 1.0; label=:zz)
        objective!(pre, :min; input=(t, u, v) -> u^2)
        time_dependence!(pre; autonomous=true)
        return pre
    end
    labels(p) = [t.label for t in hamiltonian_terms(p)]
    message(f) =
        try
            f()
            ""
        catch e
            sprint(showerror, e)
        end
    pre = chain()
    @test labels(pre) == [:x, :zz_1, :zz_2]
    # read: a vector for the group, a term for its own label
    qu = build(pre)
    for p in (pre, qu)
        @test [t.label for t in hamiltonian_term(p, :zz)] == [:zz_1, :zz_2]
        @test hamiltonian_term(p, "zz_2").sites == [2, 3]
        @test hamiltonian_term(p, :x).label === :x
    end
    @test hamiltonian_term(pre, :y) === nothing
    @test contains(
        message(() -> hamiltonian_term(qu, :y)), "known labels: :x, :zz_1, :zz_2, :zz"
    )
    # update: the coefficient and what it uses
    update_hamiltonian_term!(pre, :zz; coefficient=(t, u, v) -> u, uses=:control)
    @test all(t -> t.uses == Set([:control]), hamiltonian_term(pre, :zz))
    @test hamiltonian_term(pre, :x).coefficient == 2.0
    update_hamiltonian_term!(pre, "zz"; coefficient=3)
    @test all(t -> t.coefficient === 3.0, hamiltonian_term(pre, :zz))
    # a matrix is that of one term
    before = hamiltonian_terms(pre)
    msg = message(
        () -> update_hamiltonian_term!(pre, :zz; matrix=kron(SX, SX), sites=(1, 2))
    )
    @test contains(msg, "the label :zz is that of 2 terms, :zz_1, :zz_2")
    @test_throws IncorrectArgument update_hamiltonian_term!(pre, :zz; matrix=kron(SX, SX))
    @test_throws IncorrectArgument update_hamiltonian_term!(pre, :zz; sites=(1, 2))
    @test hamiltonian_terms(pre) == before
    update_hamiltonian_term!(pre, :zz_1; matrix=kron(SX, SX), sites=(1, 2))
    @test hamiltonian_term(pre, :zz_1).matrix == kron(SX, SX)
    # no other term takes the label of the group, nor a group that of a term
    msg = message(() -> hamiltonian_term!(pre, 1, SZ, 1.0; label=:zz))
    @test contains(msg, "the label :zz is that of the terms :zz_1, :zz_2")
    @test_throws PreconditionError hamiltonian_term!(pre, ZZ, 1.0; label=:x)
    remove_hamiltonian_term!(pre, :zz_1)
    @test_throws PreconditionError hamiltonian_term!(pre, ZZ, 1.0; label=:zz)
    @test labels(pre) == [:x, :zz_2]
    # one term is left in the group: it can have a new matrix
    update_hamiltonian_term!(pre, :zz; matrix=kron(SZ, SX), sites=(2, 3))
    @test hamiltonian_term(pre, :zz_2).matrix == kron(SZ, SX)
    # remove, and replace
    pre = chain()
    remove_hamiltonian_term!(pre, :zz)
    @test labels(pre) == [:x]
    hamiltonian_term!(pre, 2, SZ, 1.0; label=:zz)
    @test labels(pre) == [:x, :zz]
    hamiltonian_term!(pre, ZZ, 1.0; label=:zz, replace=true)
    @test labels(pre) == [:x, :zz_1, :zz_2]
    # a term of the group replaced on its own stays in it; replaced by several, it does not
    pre = chain()
    hamiltonian_term!(pre, (1, 3), kron(SX, SX), 1.0; label=:zz_1, replace=true)
    @test labels(pre) == [:x, :zz_1, :zz_2]
    update_hamiltonian_term!(pre, :zz; coefficient=3)
    @test [t.coefficient for t in hamiltonian_term(pre, :zz)] == [3.0, 3.0]
    hamiltonian_term!(pre, ZZ, 1.0; label=:zz, replace=true)
    @test labels(pre) == [:x, :zz_1, :zz_2]
    hamiltonian_term!(pre, ZZ, 1.0; label=:zz_1, replace=true)
    @test labels(pre) == [:x, :zz_1_1, :zz_1_2, :zz_2]
    @test length(hamiltonian_term(pre, :zz_1)) == 2
    # a default label is not that of a group
    pre = chain()
    remove_hamiltonian_term!(pre, :x)
    hamiltonian_term!(pre, ZZ, 1.0; label=:term_1)
    hamiltonian_term!(pre, 1, SX, 1.0)
    @test last(labels(pre)) === :term_2
end

@testset "the state declared again from its getters" begin
    for shape in (:propagator, :state, 3, 1)
        pre = PreModel()
        quantum_state!(pre, [2, 3], shape, "ψ")
        S, k = state_shape(pre), state_count(pre)
        new = PreModel()
        quantum_state!(new, site_dimensions(pre), S, "ψ"; count=k)
        @test new.state == pre.state && state_shape(new) === S && state_count(new) == k
    end
    pre = PreModel()
    @test_throws IncorrectArgument quantum_state!(pre, [2], :states)
    for k in (0, true, "2")
        @test_throws IncorrectArgument quantum_state!(pre, [2], :states; count=k)
    end
    @test_throws IncorrectArgument quantum_state!(pre, [2], :state; count=2)
    @test_throws IncorrectArgument quantum_state!(pre, [2], 3; count=2)
    @test pre.state === nothing
end
