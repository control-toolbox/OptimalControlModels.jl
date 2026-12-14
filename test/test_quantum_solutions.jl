module TestQuantumSolutions

using Test, LinearAlgebra
using OptimalControlModels
using OptimalControlModels.Quantum
using OptimalControlModels.TestKit: check_solution
using OptimalControlModels.Quantum.QuantumTestKit: problem, exact_solutions, exact_solution
const OCM = OptimalControlModels

const X1 = first(spin_matrices(2))
const G = collect(range(0, 1; length=21))
reasons(sol; grid=G) = [i.msg for i in check_solution(sol; grid)]

# the same rotation for the propagator, with a constraint of each kind of the quantum models
function gate_model(; criterion=:min)
    s = criterion === :min ? 1 : -1
    pre = PreModel()
    time!(pre; t0=0, tf=1)
    time_point!(pre, "half"; t=0.5)
    quantum_state!(pre, [2], :propagator, "U")
    control!(pre, 1)
    variable!(pre, 1)
    hamiltonian_term!(pre, 1, X1, (t, u, v) -> u; uses=:control)
    constraint!(pre, :point; equals=-2im * X1, label=:gate)
    constraint!(pre, :input; f=(r, t, u, v) -> (r[1]=u; nothing), ub=4, label=:bound)
    constraint!(pre, :static; f=(r, v) -> (r[1]=v; nothing), lb=0, label=:positive)
    objective!(pre, criterion; input=(t, u, v) -> s * u^2 / 2)
    time_dependence!(pre; autonomous=true)
    return build(pre)
end
Uq(t) = exp(-im * π * t * X1)
Pq(t) = -2π * im * X1 * Uq(t)
const GATE = vec(Pq(1))
function gate_solution(; criterion=:min, kw...)
    return Solution(
        gate_model(; criterion);
        state=Uq,
        control=t -> float(π),
        variable=1.0,
        costate=Pq,
        objective=π^2 / 2,
        successful=true,
        multipliers=(point=(equality=[real(GATE); imag(GATE)],), input=(;), static=(;)),
        kw...,
    )
end

@testset "the state and the costate have the shape of the state" begin
    sol = gate_solution()
    @test state(sol)(0.5) ≈ Uq(0.5) && size(costate(sol)(0.5)) == (2, 2)
    @test size(state(sol)(G)) == (2, 2, 21)
    @test state(sol)(G)[:, :, 3] ≈ Uq(G[3])
    # sampled
    Us, Ps = stack(Uq, G), stack(Pq, G)
    S = gate_solution(; state=(G, Us), costate=(G, Ps))
    @test values(state(S)) == Us && time_grid(S) == G
    @test state(S)(G[4]) ≈ Uq(G[4])
    @test state(S)(0.5 * (G[1] + G[2])) ≈ (Uq(G[1]) + Uq(G[2])) / 2
    @test (@inferred state(S)(0.3)) isa Matrix{ComplexF64}
    out = zeros(ComplexF64, 2, 2)
    @test state(S)(out, 0.3) == state(S)(0.3)
    # a vector
    s = exact_solution(:spin_flip)
    @test state(s)(0.0) == [1, 0] && size(state(s)(G)) == (2, 21)
    @test state_dimension(s) == 2 && state_name(s) == "ψ"
end

@testset "a vector of length 1 stays a vector" begin
    pre = PreModel()
    time!(pre; t0=0, tf=1)
    quantum_state!(pre, [1], :state, "ψ")
    control!(pre, 1)
    initial_state!(pre, [1])
    hamiltonian_term!(pre, 1, [1.0;;], (t, u, v) -> u; uses=:control)
    objective!(pre, :min; input=(t, u, v) -> u^2)
    time_dependence!(pre; autonomous=true)
    qu = build(pre)
    mk(x) = Solution(qu; state=x, control=t -> 0.0, objective=0.0, successful=true)
    @test state(mk(t -> [1.0 + 0im]))(0.5) == [1]
    S = mk(([0.0, 1.0], ComplexF64[1 1]))
    @test state(S)(0.5) == [1] && state(S)([0.0, 0.5, 1.0]) == [1 1 1]
    @test_throws InconsistentSolution mk(t -> 1.0 + 0im)
end

@testset "the type of a solution is known to the compiler" begin
    OCMQ = OptimalControlModels.Quantum
    for shape in (:state, 2, :propagator)
        pre = PreModel()
        time!(pre; t0=0.0, tf=1.0)
        quantum_state!(pre, [2, 2], shape)
        shape === :state && initial_state!(pre, [1, 0, 0, 0])
        shape === 2 && initial_state!(pre, [1 0; 0 1; 0 0; 0 0])
        control!(pre, 1)
        hamiltonian_term!(pre, 1, [0 1; 1 0], (t, u, v) -> u; uses=:control)
        objective!(pre, :min; mayer=(q0, qf, v) -> abs2(qf[1]))
        time_dependence!(pre; autonomous=true)
        qu = build(pre)
        sz = OCMQ.state_size(state(qu))
        @test typeof(state(qu)) === OCMQ.QuantumState{shape === 2 ? :states : shape,sz}
        n = length(sz)
        solve(qu, X) = Solution(qu; state=X, control=t -> t, objective=1.0, successful=true)
        g = [0.0, 0.5, 1.0]
        for X in (t -> fill(1.0 + t, sz), t -> fill(1.0im, sz))
            @test (@inferred state(@inferred solve(qu, X))(0.5)) isa Array{ComplexF64,n}
        end
        for E in (Float64, ComplexF64)
            X = (g, ones(E, sz..., 3))
            @test (@inferred state(@inferred solve(qu, X))(0.5)) isa Array{ComplexF64,n}
        end
    end
end

@testset "wrong shapes are reported" begin
    for x in (t -> vec(Uq(t)), (G, stack(vec ∘ Uq, G)), t -> 1.0)
        e = try
            gate_solution(; state=x, costate=x)
        catch e
            e
        end
        @test e isa InconsistentSolution && length(e.issues) == 2
        @test occursin("2 × 2", sprint(showerror, e))
    end
end

@testset "the violation of the quantum constraints is computed" begin
    sol = gate_solution(; control=t -> 5.0, variable=-0.5)
    @test computed_violation(sol, :gate) < 1e-12
    @test computed_violation(sol, :bound; grid=G) == 1.0
    @test computed_violation(sol, :positive) == 0.5
    @test computed_violation(sol; grid=G) == 1.0
    # block by block, with the arguments of the kinds :input and :static
    s = Solution(
        remove_constraint(model(sol), :gate);
        state=Uq,
        control=t -> 5.0,
        variable=-0.5,
        objective=1.0,
        successful=true,
    )
    OS = OptimalControlModels.Solutions
    @test OS._violation_of_blocks(s, G) == 1.0 == computed_violation(s; grid=G)
    @test OS._violation_of_blocks(sol, G) == 1.0        # with a constraint of kind :point
    by_label(sol, l) = OS._declared_violation(sol, l, G)
    for l in (:gate, :bound, :positive), control in (t -> 5.0, t -> 0.1 * t)
        s = gate_solution(; state=t -> Uq(t / 2), control, variable=-0.5)
        @test computed_violation(s, l; grid=G) === by_label(s, l)
        @test computed_violation(s; grid=G) ==
            maximum(l -> by_label(s, l), (:gate, :bound, :positive))
    end
    # the function of a constraint of kind :point has a known type for a constant label
    b = constraint_block(model(sol), :point)
    gate_function(b) = block_function(b, :gate)
    @test @inferred(gate_function(b)) === block_function(b, "gate")
    @test_throws PreconditionError computed_violation(sol, :bound)      # no grid
    @test computed_violation(gate_solution(; state=t -> Uq(0)), :gate) ≈ 1
    # at an interior time point, with a free final time
    qu = build(problem(:state_transfer).pre)
    s = Solution(
        qu;
        state=t -> ComplexF64[cos(t), -im * sin(t), 0],
        control=t -> [1.0, 0.0],
        variable=2.0,
        objective=1.0,
        successful=true,
    )
    @test computed_violation(s, :middle) ≈ max(sin(0.5)^2 - 0.5, 0) atol = 1e-12
    s2 = Solution(
        qu;
        state=t -> ComplexF64[cos(3t), -im * sin(3t), 0],
        control=t -> [1.0, 0.0],
        variable=2.0,
        objective=1.0,
        successful=true,
    )
    @test computed_violation(s2, :middle) ≈ sin(1.5)^2 - 0.5
    @test computed_violation(s2, :middle) === OS._declared_violation(s2, :middle, nothing)
    @test computed_violation(s2; grid=G) ==
        maximum(l -> OS._declared_violation(s2, l, G), constraint_labels(qu))
end

@testset "the type of a violation is known to the compiler" begin
    # Julia 1.10 does not find it
    VERSION < v"1.12" && return @test_skip false
    for s in (gate_solution(), exact_solution(:spin_flip)), l in constraint_labels(model(s))
        @test @inferred(computed_violation(s, l; grid=G)) isa Float64
        @test @inferred(computed_violation(s; grid=G)) isa Float64
    end
end

@testset "several constraints at time points, fixed and free" begin
    pre = PreModel()
    variable!(pre, 2, "v")
    time!(pre; t0=0, indf=1)
    time_point!(pre, "a"; t=1 // 2)
    time_point!(pre, "b"; ind=2)
    quantum_state!(pre, [2], :state, "ψ")
    control!(pre, 1)
    initial_state!(pre, basis_state([2], [0]))
    hamiltonian_term!(pre, 1, X1, (t, u, v) -> u; uses=:control)
    two(c, q, v) = (c[1]=abs2(q[1]); c[2]=v[1]; nothing)
    constraint!(pre, :point; f=two, time="a", lb=[0, 0], ub=[0.5, 1], label=:a2)
    constraint!(pre, :point; equals=1im, rg=2:2, time="b", label=:b1)
    constraint!(pre, :point; f=Expectation([1 0; 0 0]), ub=0.25, label=:end1)
    objective!(pre, :min; mayer=(q0, qf, v) -> v[1])
    time_dependence!(pre; autonomous=true)
    qu = build(pre)
    OS = OptimalControlModels.Solutions
    mk(v) = Solution(
        qu;
        state=t -> ComplexF64[cos(t), -im * sin(t)],
        control=t -> 1.0,
        variable=v,
        objective=v[1],
        successful=true,
    )
    for v in ([2.0, 1.5], [1.0, 0.25], [0.4, 0.2], [2.0, 3.0])
        s = mk(v)
        ls = constraint_labels(qu)
        ref = [OS._declared_violation(s, l, nothing) for l in ls]
        @test [computed_violation(s, l) for l in ls] == ref
        @test computed_violation(s) == computed_violation(s; grid=[0.0]) == maximum(ref)
    end
    @test computed_violation(mk([2.0, 1.5]), :a2) == 1.0
    @test computed_violation(mk([0.4, 0.2]), :a2) == Inf          # 1/2 is after tf
    @test computed_violation(mk([2.0, 3.0]), :b1) == Inf          # v₂ is after tf
    @test computed_violation(mk([2.0, 3.0]), :end1) == 0.0
    @test_throws IncorrectArgument OptimalControlModels.Times.on_point(
        identity, OptimalControlModels.times(qu), :nope
    )
end

@testset "the exact solutions pass the checker, perturbed ones do not" begin
    @test exact_solutions() == [:spin_flip]
    @test_throws IncorrectArgument exact_solution(:spin_chain)
    @test isempty(reasons(exact_solution(:spin_flip)))
    @test isempty(reasons(gate_solution()))
    # the same costate and multipliers for the maximisation of the opposite
    @test isempty(reasons(gate_solution(; criterion=:max)))
    s = exact_solution(:spin_flip)
    ν = multipliers(s, :point)
    change(; kw...) = Solution(
        model(s);
        state=state(s),
        control=control(s),
        costate=costate(s),
        objective=0.0,
        successful=true,
        multipliers=(point=ν,),
        kw...,
    )
    has(rs, what) = any(contains(what), rs)
    @test has(reasons(change(; costate=t -> -costate(s)(t))), "stationarity")
    # the conjugate of the costate: the real inner product is not respected
    @test has(reasons(change(; costate=t -> conj(costate(s)(t)))), "costate equation")
    @test has(reasons(change(; multipliers=(point=(;),))), "transversality at tf")
    # not given: not checked, and not taken as zero
    @test has(reasons(change(; multipliers=(;))), "multipliers of :point were not given")
    @test !has(reasons(change(; multipliers=(;))), "fails")
    @test has(reasons(change(; state=t -> -state(s)(t))), "the initial state")
    @test has(reasons(change(; control=t -> 0.0)), "the dynamics")
    # no condition at t0, where the state is a datum
    @test !has(reasons(change(; multipliers=(point=(;),))), "transversality at t0")
end

@testset "a Mayer cost and an integral cost on a complex state" begin
    # transversality with a functional: the gradient of 1 - |⟨φ, q⟩|² is -2 ⟨φ, q⟩ φ
    X = X1
    φ = basis_state([2], [1])
    θ = 1.0                                   # u = θ, and θ a = sin(θ) / 2
    a = sin(θ) / (2θ)
    pre = PreModel()
    time!(pre; t0=0, tf=1)
    quantum_state!(pre, [2], :state, "ψ")
    control!(pre, 1)
    initial_state!(pre, basis_state([2], [0]))
    hamiltonian_term!(pre, 1, X, (t, u, v) -> u; uses=:control)
    objective!(pre, :min; mayer=TransferInfidelity(φ), input=(t, u, v) -> a * u^2 / 2)
    time_dependence!(pre; autonomous=true)
    q(t) = exp(-im * θ * t * X) * basis_state([2], [0])
    z = dot(φ, q(1))
    p(t) = exp(-im * θ * (t - 1) * X) * (2z * φ)
    sol = Solution(
        build(pre);
        state=q,
        control=t -> θ,
        costate=p,
        objective=1 - abs2(z) + a * θ^2 / 2,
        successful=true,
    )
    @test isempty(reasons(sol))
end

@testset "a constraint at an interior time: its jump is reported as not checked" begin
    qu = build(problem(:state_transfer).pre)
    s = Solution(
        qu;
        state=t -> ComplexF64[1, 0, 0],
        control=t -> [0.0, 0.0],
        variable=2.0,
        costate=t -> zeros(ComplexF64, 3),
        objective=1.0,
        successful=true,
    )
    @test any(contains("jump"), reasons(s; grid=[0.5, 1.0]))
end

@testset "a time point at the final time, or after it" begin
    # a fixed time point equal to tf is the final time
    pre = PreModel(model(exact_solution(:spin_flip)))
    time_point!(pre, "end"; t=1)
    target = -im * basis_state([2], [1])
    remove_constraint!(pre, :target)
    constraint!(pre, :point; equals=target, time="end", label=:target)
    s = exact_solution(:spin_flip)
    sol = Solution(
        build(pre);
        state=state(s),
        control=control(s),
        costate=costate(s),
        objective=objective(s),
        successful=true,
        multipliers=(point=multipliers(s, :point),),
    )
    @test isempty(reasons(sol))
    # a free final time before a fixed time point: an infeasible iterate, not an error
    qu = build(problem(:state_transfer).pre)
    early = Solution(
        qu;
        state=t -> ComplexF64[1, 0, 0],
        control=t -> [0.0, 0.0],
        variable=0.4,
        costate=t -> zeros(ComplexF64, 3),
        objective=1.0,
        successful=false,
    )
    g = [0.0, 0.2, 0.4]
    @test computed_violation(early, :middle) == Inf
    @test computed_violation(early, :duration) ≈ 0.6
    @test computed_violation(early; grid=g) == Inf
    @test any(contains("outside"), reasons(early; grid=g))
end

# the spin flip in a time T
function flip(T; kw...)
    pre = PreModel()
    time!(pre; t0=0, tf=T)
    quantum_state!(pre, [2], :state, "ψ")
    control!(pre, 1)
    initial_state!(pre, basis_state([2], [0]))
    hamiltonian_term!(pre, 1, X1, (t, u, v) -> u; uses=:control)
    constraint!(pre, :point; equals=-im * basis_state([2], [1]), label=:target)
    objective!(pre, :min; input=(t, u, v) -> u^2 / 2)
    time_dependence!(pre; autonomous=true)
    a = π / T
    parts = (
        state=t -> [cos(a * t / 2) + 0im, -im * sin(a * t / 2)],
        control=t -> a,
        costate=t -> [-2a * sin(a * t / 2) + 0im, -2a * im * cos(a * t / 2)],
        objective=a^2 * T / 2,
        successful=true,
        multipliers=(point=(equality=[-2a, 0.0, 0.0, 0.0],),),
    )
    return Solution(build(pre); merge(parts, values(kw))...)
end

@testset "the checker on a pulse of a microsecond" begin
    for T in (1.0, 1e-6, 1e-9)
        g = range(0, T; length=21)
        @test isempty(reasons(flip(T); grid=g))
        rs = reasons(flip(T; control=t -> 0.0); grid=g)
        @test any(contains("the dynamics"), rs) && any(contains("stationarity"), rs)
    end
end

# a trajectory type of a producer, with real values
struct RealSpin <: OCM.Trajectories.AbstractTrajectory{(2,)}
    domain::Tuple{Float64,Float64}
end
OCM.Trajectories.value_at(::RealSpin, t) = [1.0, 0.0]
OCM.Trajectories.with_domain(::RealSpin, d) = RealSpin(Float64.(d))
OCM.Trajectories.time_grid(::RealSpin) = [0.0, 1.0]

@testset "real values given for a complex state are converted to complex" begin
    n = length(G)
    for x in (
        t -> [1.0, 0.0],
        (G, [ones(1, n); zeros(1, n)]),
        OCM.ConstantTrajectory([1.0, 0.0]),
        RealSpin((0.0, 1.0)),
        t -> t < 0.5 ? [1.0, 0.0] : [1.0 + 0im, 0.0],       # real, then complex
    )
        sol = flip(1.0; state=x, costate=x)
        for X in (state(sol), costate(sol))
            @test X(0.5) == [1, 0] && X(0.5) isa Vector{ComplexF64}
            @test X([0.25, 0.75]) isa Matrix{ComplexF64}
            out = zeros(ComplexF64, 2)
            @test X(out, 0.5) === out == [1, 0]
            @test_throws DomainError X(2.0)
        end
    end
    sol = flip(1.0; state=RealSpin((0.0, 1.0)), costate=(G, [ones(1, n); zeros(1, n)]))
    @test time_grid(sol) == [0.0, 1.0] && values(costate(sol)) isa Matrix{ComplexF64}
    @test OCM.Trajectories.with_domain(state(sol), (0.0, 0.5))(0.5) isa Vector{ComplexF64}
end

@testset "display" begin
    file = joinpath(@__DIR__, "snapshots", "solution_spin_flip.txt")
    sol = exact_solution(:spin_flip)
    text = string(sprint(show, MIME"text/plain"(), sol), "\n\n", sprint(show, sol))
    get(ENV, "OCM_UPDATE_SNAPSHOTS", "") == "true" && write(file, text)
    @test isfile(file)
    isfile(file) && @test text == read(file, String)
end

end
