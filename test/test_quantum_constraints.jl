# Functionals, integral cost on the control, kinds :input, :static and :point.
# `CNOT`, `SX`, `two_spins`, … are in test_quantum.jl.
using LinearAlgebra: LinearAlgebra, Diagonal, diag, dot, tr
using OptimalControlModels: MayerTerm, LagrangeTerm
using OptimalControlModels.Quantum: InputCostTerm, LocalOperator
using OptimalControlModels.Quantum: StateEntries, PointDeclaration

using Random: Random
# random draws from a seed set again at the start of each testset, so that a failure can be
# reproduced
const RNG_QC = Random.MersenneTwister(3)
random_state(n, k) = Matrix(qr(randn(RNG_QC, ComplexF64, n, n)).Q)[:, 1:k]
random_state(n) = random_state(n, 1)[:, 1]

# a transfer between states, on a spin 1 and a qubit
function transfer(; shape=:state)
    pre = PreModel()
    time!(pre; t0=0, tf=2.0)
    quantum_state!(pre, [3, 2], shape, "ψ")
    control!(pre, 1)
    variable!(pre, 2)
    E = basis_states([3, 2], [(0, 0), (1, 1)])
    initial_state!(pre, shape === :state ? E[:, 1] : E)
    hamiltonian_term!(pre, 1, spin_matrices(3)[1], (t, u, v) -> u; uses=:control)
    hamiltonian_term!(pre, 2, SZ, 1.0)
    objective!(pre, :min; input=(t, u, v) -> u^2)
    time_dependence!(pre; autonomous=true)
    return pre
end

@testset "functionals: values" begin
    Random.seed!(RNG_QC, 3)
    Random.seed!(1)
    for (n, k) in ((4, 4), (6, 2), (5, 1))
        q, V = random_state(n, k), random_state(n, k)
        z = tr(V' * q)
        for phase in (:free, :fixed)
            F = GateInfidelity(V; phase)
            x = phase === :free ? 1 - abs2(z) / k^2 : 1 - real(z) / k
            @test F(q) ≈ x && F(q) isa Float64
            @test gate_infidelity(q, V; phase) == F(q)
            @test F(V) ≈ 0 atol = 1e-14
        end
        # a global phase, and one phase per column
        p = cis(0.7)
        @test GateInfidelity(V)(p * V) ≈ 0 atol = 1e-14
        @test GateInfidelity(V; phase=:fixed)(p * V) ≈ 1 - cos(0.7)
        F = TransferInfidelity(V)
        @test F(V * Diagonal(cis.(1:k))) ≈ 0 atol = 1e-14
        @test F(q) ≈ 1 - sum(abs2, diag(V' * q)) / k && transfer_infidelity(q, V) == F(q)
        A = randn(RNG_QC, ComplexF64, n, n)
        P = A + A'
        @test Expectation(P)(q) ≈ real(tr(q' * P * q)) / k
        @test expectation(q, P) ≈ Expectation(P)(q)
    end
    # vectors
    q, φ = random_state(6), random_state(6)
    @test GateInfidelity(φ)(q) ≈ TransferInfidelity(φ)(q) ≈ 1 - abs2(dot(φ, q))
    # local operators, with a multiple of the identity
    dims = [2, 3, 2]
    A = randn(RNG_QC, ComplexF64, 4, 4)
    P =
        LocalOperator(dims, (3, 1), A + A') +
        2 * LocalOperator(dims, 2, spin_matrices(3)[2])
    P += 0.3
    for q in (random_state(12), random_state(12, 3))
        @test Expectation(P)(q) ≈ expectation(q, Matrix(P)) ≈ expectation(q, P)
    end
    # the shapes of a cost
    F = GateInfidelity(CNOT)
    q = random_state(4, 4)
    @test F(nothing, q, nothing) == F(q) == F(nothing, q, [1.0], 2.0)
    @test @inferred(F(q)) isa Float64 &&
        @inferred(Expectation(P)(random_state(12))) isa Float64
    G, S, N = F, TransferInfidelity(CNOT), Expectation(kron(SZ, SZ))
    for f in (G, S, N)
        f(q)
        @test allocs(f, q) == 0
    end
    # number types
    @test GateInfidelity(ComplexF32.(CNOT))(ComplexF32.(q)) isa Float32
    @test GateInfidelity(big.(CNOT))(q) isa BigFloat
end

@testset "functionals: checks, equality, display" begin
    Random.seed!(RNG_QC, 3)
    bad(f) = quantum_error(f) isa IncorrectArgument
    @test bad(() -> GateInfidelity(2CNOT)) && bad(() -> TransferInfidelity([1.0, 1.0]))
    @test bad(() -> GateInfidelity(CNOT; phase=:none)) && bad(() -> GateInfidelity("CNOT"))
    @test bad(() -> GateInfidelity(zeros(0, 0))) && bad(() -> Expectation(1))
    @test bad(() -> Expectation(ladder_matrix(2))) && bad(() -> Expectation(ones(2, 3)))
    @test bad(() -> Expectation(LocalOperator([2, 2], 1, ladder_matrix(2))))
    q = random_state(4, 4)
    @test is_lazy_size_error(() -> gate_infidelity(q, CNOT[:, 1:2]))
    @test is_lazy_size_error(() -> transfer_infidelity(q, q[:, 1]))
    @test is_lazy_size_error(() -> expectation(q, SZ))
    @test is_lazy_size_error(() -> Expectation(SZ)(q))
    @test bad(() -> expectation(q[1:2, :], ladder_matrix(2)))
    @test bad(() -> gate_infidelity(q, CNOT; phase=:none))
    @test quantum_error(() -> gate_infidelity(q, CNOT; phase=:none)).msg == "phase is :none"
    same(a, b) = a == b && hash(a) == hash(b)
    V = float.(CNOT)
    F = GateInfidelity(V)
    V[1] = 5                                    # not shared
    @test same(F, GateInfidelity(CNOT)) && F != GateInfidelity(CNOT; phase=:fixed)
    @test F != TransferInfidelity(CNOT) &&
        same(TransferInfidelity(CNOT), TransferInfidelity(-(-CNOT)))
    Z1 = LocalOperator([2, 2], 1, SZ)
    @test same(Expectation(Z1), Expectation(1 * Z1)) && Expectation(Z1) != Expectation(2Z1)
    for f in (
        F,
        TransferInfidelity(CNOT),
        Expectation(SZ),
        Expectation(Z1),
        StateEntries((1:2, 1:1)),
    )
        @test length(sprint(show, f)) < 80
    end
end

@testset "costs" begin
    Random.seed!(RNG_QC, 3)
    # functionals by value, functions by identity
    function gate(F; kw...)
        pre = two_spins()
        objective!(pre, :min; mayer=F, replace=true, kw...)
        return pre
    end
    qu = build(gate(GateInfidelity(CNOT)))
    @test @inferred(mayer(qu)) isa GateInfidelity && mayer(qu).target == CNOT
    pre = PreModel(qu)
    objective!(pre, :min; mayer=GateInfidelity(CNOT), replace=true)
    @test build(pre) == qu && hash(build(pre)) == hash(qu)
    objective!(pre, :min; mayer=GateInfidelity(CNOT; phase=:fixed), replace=true)
    @test build(pre) != qu
    @test !has_input_cost(qu) && quantum_error(() -> input_cost(qu)) isa PreconditionError
    # the integral cost on the control
    l = (t, u, v) -> sum(abs2, u)
    qu = build(gate(GateInfidelity(CNOT); input=l, lagrange=Expectation(kron(SZ, SZ))))
    @test @inferred(input_cost(qu)) === l && has_input_cost(qu) && has_lagrange_cost(qu)
    @test map(nameof ∘ typeof, OCM.terms(objective(qu))) ==
        (:MayerTerm, :LagrangeTerm, :InputCostTerm)
    q = initial_state(qu)
    @test lagrange(qu)(0.0, q, [0.0, 0.0], nothing) ≈ 0 atol = 1e-15
    @test build(PreModel(qu)) == qu
    @test isempty(OCM.TestKit.check_conventions(qu))
    # only the functions of the user are transformed
    k = Ref(0)
    qu2 = OCM.map_functions(f -> (k[] += 1; (args...) -> f(args...)), qu)
    @test mayer(qu2) === mayer(qu) && lagrange(qu2) === lagrange(qu)
    @test k[] == 4 && input_cost(qu2)(0.0, [1.0, 2.0], nothing) == 5     # 2 drives, disk
    # alone, and as a term
    pre = two_spins()
    objective!(pre, :max; input=l, replace=true)
    @test !has_mayer_cost(build(pre))
    objective!(pre, :max, InputCostTerm(l); replace=true)
    @test input_cost(build(pre)) === l
    # refused
    @test_throws IncorrectArgument objective!(pre; input=3, replace=true)
    F = GateInfidelity(CNOT)
    @test_throws IncorrectArgument objective!(pre; input=F, replace=true)
    @test_throws IncorrectArgument InputCostTerm(F)
    # sizes
    @test reported(gate(GateInfidelity(CNOT[:, 1:2])), "the Mayer cost: the target is")
    @test reported(gate(TransferInfidelity(CNOT[:, 1])), "a vector of length 4")
    @test reported(gate(Expectation(SZ)), "the operator is 2 × 2, and the state has 4 rows")
    P = Expectation(LocalOperator([4], 1, kron(SZ, SZ)))
    @test reported(gate(P), "the operator is on sites of dimensions (4)")
    @test reported(gate(F; lagrange=P), "the Lagrange cost: the operator")
    # a real state
    pre = PreModel()
    time!(pre; t0=0, tf=1)
    state!(pre, 2)
    dynamics!(pre, (dx, t, x, u, v) -> (dx.=0; nothing))
    objective!(pre; input=(t, u, v) -> 1.0)
    time_dependence!(pre; autonomous=true)
    @test only(reasons(pre)) ==
        "the cost has an integral given by the keyword input, and the state is real"
end

@testset ":input and :static" begin
    Random.seed!(RNG_QC, 3)
    pre = transfer()
    c! = (c, t, u, v) -> (c[1]=u^2; c[2]=t + v[1]; nothing)
    constraint!(pre, :input; f=c!, lb=[0, -1], ub=[1, 5], codim_f=2, label=:c)
    constraint!(pre, :input; f=(c, t, u, v) -> (c[1]=u; nothing), ub=3)
    h! = (c, v) -> (c[1]=v[1]^2 + v[2]; nothing)
    constraint!(pre, :static; f=h!, ub=1)
    qu = build(pre)
    @test constraint_labels(qu) == [:c, :input_1, :static_1]
    @test dim_constraints(qu, :input) == 3 && dim_constraints(qu, :static) == 1
    @test dim_constraints(qu, :point) == 0 && dim_path_constraints_nl(qu) == 0
    val = zeros(3)
    f! = block_function(constraint_block(qu, :input))
    v = [0.5, 0.25]
    f!(val, 1.0, 2.0, v)
    @test val == [4, 1.5, 2] && allocs(f!, val, 1.0, 2.0, v) == 0
    @test constraint_function(qu, :c)(1.0, 2.0, v) == [4, 1.5]
    @test constraint_function(qu, :static_1)(v) === 0.5
    @test constraint_rows(qu, :static_1) == (:static, [1])
    @test constraint_bounds(qu, :c) == ([0, -1], [1, 5])
    @test build(PreModel(qu)) == qu
    @test isempty(OCM.TestKit.check_conventions(qu))
    qu2 = update_constraint(qu, :static_1; ub=2)
    @test upper_bounds(constraint_block(qu2, :static)) == [2]
    # refused
    F = TransferInfidelity(initial_state(qu))
    for k in (:input, :static, :path, :boundary)
        e = quantum_error(() -> constraint!(pre, k; f=F, ub=1))
        @test e isa IncorrectArgument && occursin(":point", e.suggestion)
    end
    @test_throws IncorrectArgument constraint!(pre, :input; f=c!)
    @test_throws IncorrectArgument constraint!(pre, :static; f=h!, ub=1, rg=1)
    # a function of the time only, without control nor variable, is refused by `build`
    pre = PreModel()
    time!(pre; t0=0, tf=1)
    quantum_state!(pre, [2], :propagator)
    hamiltonian_term!(pre, 1, SZ, 1)
    objective!(pre; mayer=GateInfidelity([0 1; 1 0]))
    time_dependence!(pre; autonomous=false)
    constraint!(pre, :input; f=(c, t, u, v) -> (c[1]=t; nothing), ub=1)
    @test_throws InconsistentModel build(pre)
    control!(pre, 1)
    @test constraint_function(build(pre), :input_1)(0.5, 0.0, nothing) == 0.5
end

@testset ":point" begin
    Random.seed!(RNG_QC, 3)
    pre = transfer()
    time_point!(pre, "τ"; ind=2)
    time_point!(pre, "s"; t=0.5)
    φ = basis_state([3, 2], (2, 0))
    P = LocalOperator([3, 2], 1, Diagonal([0, 1, 0]))
    constraint!(pre, :point; f=TransferInfidelity(φ), ub=0.01, label=:transfer)
    constraint!(pre, :point; f=Expectation(P), ub=0.1, time="τ", label=:leak)
    d! = (c, q, v) -> (c[1]=abs2(q[1]); c[2]=real(q[2]) + v[1]; nothing)
    constraint!(pre, :point; f=d!, lb=[0, 0], ub=[1, 2], time=:s, label=:d)
    qu = build(pre)
    @test [constraint(qu, l).time for l in constraint_labels(qu)] == ["tf", "τ", "s"]
    @test constraint(qu, :transfer).f == TransferInfidelity(φ)
    @test OCM.time_value(time_point(qu, constraint(qu, :leak).time), [0.3, 0.9]) == 0.9
    b = constraint_block(qu, :point)
    @test dim_constraints(qu, :point) == 4 && rows(b, :d) == [3, 4]
    @test upper_bounds(b) == [0.01, 0.1, 1, 2]
    q, v = random_state(6), [0.5, 1.5]
    val = zeros(4)
    for l in constraint_labels(qu)
        f! = block_function(b, l)
        f!(view(val, rows(b, l)), q, v)
    end
    @test val ==
        reduce(vcat, constraint_function(qu, l)(q, v) for l in constraint_labels(qu))
    @test block_function(b, "d") === d! && allocs(block_function(b, :leak), val, q, v) == 0
    @test_throws PreconditionError block_function(b, :nope)
    @test_throws PreconditionError block_function(b)
    @test constraint_function(qu, :transfer)(q, v) == TransferInfidelity(φ)(q)
    @test constraint_function(qu, :leak)(q, v) ≈ abs2(q[3]) + abs2(q[4])
    @test constraint_function(qu, :d)(q, v) == [abs2(q[1]), real(q[2]) + 0.5]
    @test build(PreModel(qu)) == qu && hash(build(PreModel(qu))) == hash(qu)
    @test isempty(OCM.TestKit.check_conventions(qu))
    qu2 = OCM.map_functions(f -> (args...) -> f(args...), qu)
    @test constraint(qu2, :leak).f == Expectation(P) && constraint(qu2, :d).f !== d!
    @test constraint_function(qu2, :d)(q, v) == constraint_function(qu, :d)(q, v)
    qu2 = update_constraint(qu, :leak; time="tf", ub=0.2)
    @test constraint(qu2, :leak).time == "tf" && constraint(qu, :leak).ub == [0.1]
    @test remove_constraint(remove_constraint(qu, :leak), :d) != qu
    # an empty block
    @test OCM.dimension(constraint_block(build(transfer()), :point)) == 0
    # refused
    F = TransferInfidelity(φ)
    point(; kw...) = quantum_error(() -> constraint!(pre, :point; kw...))
    @test point(; f=F, ub=1, time="t0") isa IncorrectArgument
    @test point(; f=F, ub=1, time=2.0) isa IncorrectArgument
    @test point(; f=F, ub=[1, 2]) isa IncorrectArgument
    @test point(; f=F, ub=1, rg=1) isa IncorrectArgument
    @test point(; ub=1) isa IncorrectArgument
    # seen by `build`
    remove_time_point!(pre, "s")
    @test reported(pre, "the constraint :d is at the time point \"s\", not declared")
    quantum_state!(pre, [2, 3], :state, "ψ"; replace=true)
    @test reported(
        pre, "the constraint :leak: the operator is on sites of dimensions (3, 2)"
    )
    quantum_state!(pre, [3], :state, "ψ"; replace=true)
    @test reported(pre, "the constraint :transfer: the target is a vector of length 6")
end

@testset "strict target" begin
    Random.seed!(RNG_QC, 3)
    pre = transfer()
    time_point!(pre, "s"; t=0.5)
    φ = basis_state([3, 2], (2, 0)) * cis(0.3)
    constraint!(pre, :point; equals=φ, label=:whole)
    constraint!(pre, :point; equals=0, rg=2, time="s", label=:one)
    constraint!(pre, :point; equals=[0.6im, 0.8], rg=[4, 1], label=:two)
    qu = build(pre)
    d = constraint(qu, :whole)
    @test d.f == StateEntries(nothing) && d.equals == φ && d.time == "tf"
    @test d.lb == d.ub == [real(φ); imag(φ)]
    @test constraint(qu, :one).f == StateEntries(2:2) && constraint(qu, :one).equals == [0]
    q, v = random_state(6), [0.0, 0.0]
    @test constraint_function(qu, :whole)(q, v) == [real(q); imag(q)]
    @test constraint_function(qu, :one)(q, v) == [real(q[2]), imag(q[2])]
    @test constraint_function(qu, :two)(q, v) ==
        [real(q[4]), real(q[1]), imag(q[4]), imag(q[1])]
    @test constraint_bounds(qu, :two) == ([0, 0.8, 0.6, 0], [0, 0.8, 0.6, 0])
    @test build(PreModel(qu)) == qu && isempty(OCM.TestKit.check_conventions(qu))
    @test OCM.map_functions(f -> (args...) -> f(args...), qu) != qu       # the drive
    val = zeros(12)
    @test allocs(StateEntries(nothing), val, q, v) == 0
    # edits
    for l in (:whole, :one, :two)
        @test constraint(update_constraint(qu, l; time="tf"), l).equals ==
            constraint(qu, l).equals
    end
    @test constraint(update_constraint(qu, :one; equals=1), :one).lb == [1, 0]
    @test_throws IncorrectArgument update_constraint(qu, :one; ub=1)
    φ[1] = 7                                    # not shared
    @test constraint(qu, :whole).equals[1] == 0
    # refused
    target(; kw...) = quantum_error(() -> constraint!(pre, :point; kw...))
    for kw in (
        (equals=[1, 2],),
        (equals=1,),
        (equals=1, rg=7),
        (equals=1, rg=(1, 1)),
        (equals=[1, 2, 3], rg=1:2),
        (equals=NaN, rg=1),
        (equals="φ",),
        (equals=1, rg=1, ub=1),
        (equals=1, rg=1, time="t0"),
    )
        @test target(; kw...) isa IncorrectArgument
    end
    @test quantum_error(() -> constraint!(PreModel(), :point; equals=1)) isa
        PreconditionError
    quantum_state!(pre, [3], :state, "ψ"; replace=true)
    @test reported(pre, "the constraint :whole: the target is a vector of length 6")
    @test reported(pre, "the constraint :two: range [4, 1] is outside 1:3")
    # entries with a tolerance
    pre = transfer()
    f = StateEntries(1:2)
    constraint!(pre, :point; f, lb=fill(-0.1, 4), ub=fill(0.1, 4), label=:near)
    qu = build(pre)
    @test constraint_function(qu, :near)(q, v) == [real(q[1:2]); imag(q[1:2])]
    @test build(PreModel(qu)) == qu
    for x in (qu, pre)
        @test occursin("real and imaginary parts", sprint(show, MIME"text/plain"(), x))
    end
    constraint!(pre, :point; f, ub=1, label=:short)
    @test reported(pre, "the constraint :short: 1 bounds are given for 4 real and")
    # matrices
    pre = transfer(; shape=2)
    Φ = random_state(6, 2)
    constraint!(pre, :point; equals=Φ, label=:whole)
    constraint!(pre, :point; equals=Φ[:, 2], rg=(1:6, 2), label=:column)
    constraint!(pre, :point; equals=Φ[[3, 1], :], rg=([3, 1], 1:2), label=:rows)
    constraint!(pre, :point; equals=im, rg=(1, 2), label=:one)
    qu = build(pre)
    q = random_state(6, 2)
    ri(x) = [vec(real(x)); vec(imag(x))]
    @test constraint_function(qu, :whole)(q, v) == ri(q)
    @test constraint_function(qu, :column)(q, v) == ri(q[:, 2])
    @test constraint_function(qu, :rows)(q, v) == ri(q[[3, 1], :])
    @test constraint_bounds(qu, :rows)[1] == ri(Φ[[3, 1], :])
    @test constraint(qu, :one).lb == [0, 1] && build(PreModel(qu)) == qu
    @test target(; equals=[1, 2], rg=1:2) isa IncorrectArgument
    @test target(; equals=Φ[:, 1]) isa IncorrectArgument
    @test target(; equals=1, rg=(1, 3)) isa IncorrectArgument
    quantum_state!(pre, [3, 2], :state, "ψ"; replace=true)
    @test reported(pre, "the constraint :column: rg is a tuple, and the state is a vector")
end

@testset "extension arguments, real state, consumers" begin
    Random.seed!(RNG_QC, 3)
    # they come last
    pre = transfer()
    argument!(pre, :parameter, LambdaArgument("λ", ["λ"]))
    update_hamiltonian_term!(pre, :term_1; coefficient=(t, u, v, λ) -> λ * u)
    objective!(
        pre,
        :min;
        mayer=Expectation(LocalOperator([3, 2], 2, SZ)),
        input=(t, u, v, λ) -> λ * u^2,
        replace=true,
    )
    constraint!(pre, :input; f=(c, t, u, v, λ) -> (c[1]=λ * u; nothing), ub=1, label=:c)
    constraint!(pre, :static; f=(c, v, λ) -> (c[1]=λ * v[1]; nothing), ub=1, label=:h)
    constraint!(
        pre, :point; f=(c, q, v, λ) -> (c[1]=λ * abs2(q[1]); nothing), ub=1, label=:d
    )
    constraint!(pre, :point; f=TransferInfidelity(initial_state(pre)), ub=1, label=:F)
    constraint!(pre, :point; equals=0, rg=1, label=:target)
    qu = build(pre)
    q = initial_state(qu)
    v = [2.0, 0.0]
    @test mayer(qu)(q, q, v, 3.0) ≈ 0.5 && input_cost(qu)(0.0, 2.0, v, 3.0) == 12
    @test constraint_function(qu, :c)(0.0, 2.0, v, 3.0) == 6
    @test constraint_function(qu, :h)(v, 3.0) == 6
    @test constraint_function(qu, :d)(q, v, 3.0) == 3
    @test constraint_function(qu, :F)(q, v, 3.0) == 0
    @test constraint_function(qu, :target)(q, v, 3.0) == [1, 0]
    @test isempty(OCM.TestKit.check_conventions(qu))
    # what a consumer treats, member by member
    all_kinds = (:input, :static, :point)
    ok = (
        dynamics=(SchrodingerDynamics,),
        terms=(MayerTerm, InputCostTerm),
        kinds=all_kinds,
        arguments=(:parameter,),
    )
    @test isnothing(check_supported(qu; ok...))
    for k in all_kinds
        issue = only(unsupported_members(qu; ok..., kinds=filter(!=(k), all_kinds)))
        @test occursin(":$k", issue.msg)
    end
    issue = only(unsupported_members(qu; ok..., terms=MayerTerm))
    @test occursin("InputCostTerm", issue.msg)
    @test length(unsupported_members(qu)) == 6
    # with a real state
    pre = PreModel()
    f = (c, args...) -> (c[1]=0; nothing)
    for k in all_kinds
        constraint!(pre, k; f, ub=1)
    end
    state!(pre, 2)
    for k in all_kinds
        @test reported(pre, "constraints :$(k)_1 of kind :$k need a quantum state")
        @test quantum_error(() -> constraint!(pre, k; f, ub=1)) isa PreconditionError
    end
    e = quantum_error(() -> constraint!(pre, :path; f=TransferInfidelity([1, 0]), ub=1))
    @test e isa IncorrectArgument && !occursin(":point", e.suggestion)
    # a functional is also a function of a real vector, not of a number
    line = PreModel()
    state!(line, 1)
    @test length(
        OCM.Quantum.functional_issues(TransferInfidelity([1]), state(line), "F")
    ) == 1
    @test isempty(
        OCM.Quantum.functional_issues(TransferInfidelity([1, 0]), state(pre), "F")
    )
    @test length(OCM.Quantum.functional_issues(Expectation(CNOT), state(pre), "F")) == 1
end

@testset "time dependence and display" begin
    Random.seed!(RNG_QC, 3)
    pre = transfer()
    time_point!(pre, "s"; t=0.5)
    constraint!(pre, :input; f=(c, t, u, v) -> (c[1]=u; nothing), ub=1, label=:c)
    constraint!(pre, :static; f=(c, v) -> (c[1]=v[1]; nothing), ub=1, label=:h)
    constraint!(pre, :point; f=(c, q, v) -> (c[1]=abs2(q[1]); nothing), ub=1, label=:d)
    constraint!(
        pre, :point; f=TransferInfidelity(initial_state(pre)), ub=1, time="s", label=:F
    )
    constraint!(pre, :point; equals=[0, 1], rg=1:2, label=:target)
    s = sprint(show, MIME"text/plain"(), build(pre))
    for text in (
        "minimise ∫ ℓ(u(t), v) dt",
        ":c  c(u(t), v) ≤ 1.0",
        ":h  h(v) ≤ 1.0",
        "d(ψ(tf), v) ≤ 1.0",
        "transfer infidelity of ψ(s) ≤ 1.0",
        "ψ[1:2](tf) fixed (4 real rows)",
    )
        @test occursin(text, s)
    end
    s = sprint(show, MIME"text/plain"(), pre)
    @test occursin("point, transfer infidelity of ψ(s) ≤ 1.0", s)
    @test !occursin("state(s)", s)
    @test occursin(
        "gate infidelity",
        sprint(
            show,
            MIME"text/plain"(),
            begin
                p = two_spins()
                objective!(p, :min; mayer=GateInfidelity(CNOT), replace=true)
                build(p)
            end,
        ),
    )
end

@testset "costs, for both types of models" begin
    Random.seed!(RNG_QC, 3)
    ocp = @def begin
        t ∈ [0, 1], time
        x ∈ R, state
        u ∈ R, control
        ẋ(t) == u(t)
        x(1) → min
    end
    @test !has_input_cost(ocp)
    @test_throws PreconditionError input_cost(ocp)
    g(x0, xf, v) = xf
    pre = PreModel()
    for wrong in ((; lagrnge=nothing), (; weight=2))
        e = try
            objective!(pre; mayer=g, wrong...)
        catch err
            err
        end
        @test e isa IncorrectArgument
        @test occursin("unknown keyword $(only(keys(wrong)))", sprint(showerror, e))
    end
    quantum_state!(pre, [2], :state)
    e = try
        objective!(pre)
    catch err
        err
    end
    @test e isa IncorrectArgument && occursin("or input", sprint(showerror, e))
end

@testset "equal operators have equal hashes" begin
    Random.seed!(RNG_QC, 3)
    table(W) =
        OCM.Quantum.QuantumSetters.OperatorTable(OCM.OrderedDict{Symbol,Any}(:W => W))
    a, b = table([0.0 1; 1 0]), table([-0.0 1; 1 0])
    @test a != b
    n = table([NaN 1; 1 0])
    @test n == copy(n) && hash(n) == hash(copy(n))
end

@testset "the identity as a target" begin
    Random.seed!(RNG_QC, 3)
    U = ComplexF64[0.6 0.8im; 0.8im 0.6]
    E = Matrix(LinearAlgebra.I, 2, 2)
    for phase in (:free, :fixed)
        @test gate_infidelity(U, LinearAlgebra.I; phase) == gate_infidelity(U, E; phase)
    end
    @test transfer_infidelity(U, LinearAlgebra.I) == transfer_infidelity(U, E)
    @test is_lazy_size_error(() -> gate_infidelity(U[:, 1], LinearAlgebra.I))
    @test is_lazy_size_error(() -> gate_infidelity(U, 2LinearAlgebra.I))
    @test_throws "Matrix(I, n, n)" GateInfidelity(LinearAlgebra.I)
    pre = PreModel()
    quantum_state!(pre, [2], :propagator)
    constraint!(pre, :point; equals=LinearAlgebra.I, label=:goal)
    constraint!(pre, :point; equals=[0.6, 0.8], rg=(1:2, 1), label=:column)
    @test_throws "norm" constraint!(pre, :point; equals=[0.6, 0.6], rg=(1:2, 1))
    constraint!(pre, :point; equals=0.6, rg=(1, 1), label=:entry)
    @test_throws "norm" constraint!(pre, :point; equals=1.1, rg=(1, 1))
end

@testset "a target changed into a bound, and the reverse" begin
    Random.seed!(RNG_QC, 3)
    pre = transfer()
    constraint!(pre, :point; equals=0, rg=1, label=:c)
    d!(r, q, v) = (r[1]=abs2(q[1]); nothing)
    @test_throws "equals is given with" update_constraint!(pre, :c; ub=0.5)
    update_constraint!(pre, :c; f=d!, ub=0.5)
    c = constraint(pre, :c)
    @test c.f === d! && c.ub == [0.5] && isnothing(c.equals)
    update_constraint!(pre, :c; ub=0.6)
    @test constraint(pre, :c).f === d!
    update_constraint!(pre, :c; equals=0, rg=2)
    @test constraint(pre, :c).equals == [0] && constraint(pre, :c).f == StateEntries([2])
    update_constraint!(pre, :c; equals=0.5)
    @test constraint(pre, :c).f == StateEntries([2])
end

@testset "a constraint at the initial time" begin
    Random.seed!(RNG_QC, 3)
    pre = transfer()
    time_point!(pre, "start"; t=0.0)
    constraint!(pre, :point; equals=0, rg=1, time="start", label=:c)
    @test any(
        i -> occursin("the initial time, where the state is known", i.msg), validate(pre)
    )
    time_point!(pre, "start"; t=0.5, replace=true)
    @test isempty(validate(pre))
end

@testset "a constraint on nothing is refused by build" begin
    function problem(; control=false, variable=false, extension=false)
        pre = PreModel()
        time!(pre; t0=0, tf=1.0)
        quantum_state!(pre, [2], :propagator, "U")
        control && control!(pre, 1)
        variable && variable!(pre, 1)
        extension && argument!(pre, :parameter, LambdaArgument("λ", ["λ"]))
        hamiltonian_term!(pre, 1, SX, 1.0)
        objective!(pre, :min; mayer=GateInfidelity([0 1; 1 0]))
        time_dependence!(pre; autonomous=true)
        return pre
    end
    static!(pre) =
        constraint!(pre, :static; f=(r, v, _...) -> (r[1]=v^2; nothing), ub=1, label=:s)
    input!(pre) =
        constraint!(pre, :input; f=(r, t, u, v, _...) -> (r[1]=1; nothing), ub=1, label=:i)
    for (declare!, label, args, others) in (
        (static!, ":s", (; variable=true), (; control=true)),
        (input!, ":i", (; variable=true), (;)),
        (input!, ":i", (; control=true), (;)),
    )
        pre = problem(; others...)
        declare!(pre)
        @test any(r -> contains(r, label) && contains(r, "there is none"), reasons(pre))
        @test_throws InconsistentModel build(pre)
        pre = problem(; others..., args...)
        declare!(pre)
        @test isempty(reasons(pre)) && build(pre) isa quModel
        # the extension arguments are arguments of the function too
        pre = problem(; others..., extension=true)
        declare!(pre)
        @test isempty(reasons(pre))
    end
    # an argument removed after the constraint
    pre = problem(; control=true, variable=true)
    static!(pre)
    remove_variable!(pre)
    @test length(reasons(pre)) == 1
end

@testset "a pre-model shows the name of its state" begin
    pre = transfer()
    constraint!(pre, :point; equals=basis_states([3, 2], [(1, 0)])[:, 1], label=:target)
    constraint!(pre, :point; f=(r, q, v) -> (r[1]=abs2(q[1]); nothing), ub=0.5, label=:half)
    constraint!(pre, :point; f=TransferInfidelity([1, 0, 0, 0, 0, 0]), ub=0.5, label=:F)
    txt = sprint(show, MIME("text/plain"), pre)
    @test contains(txt, "ψ(tf) fixed") && contains(txt, "d(ψ(tf))")
    @test contains(txt, "transfer infidelity of ψ(tf)") && !contains(txt, "state(tf)")
    # out of its pre-model, a declaration does not know the name
    d = pre.constraints[:target]
    @test contains(sprint(show, MIME("text/plain"), d), "state(tf) fixed")
end

@testset "a cost of a quantum problem is a number" begin
    block(cost) = quote
        @def begin
            t ∈ [0, 1], time
            ψ ∈ C², state
            u ∈ R², control
            ψ(0) == [1, 0]
            X = [0 1; 1 0], operator
            H = u₁(t) * X₁
            ψ̇(t) == -im * H * ψ(t)
            $cost
        end
    end
    run(cost) = Core.eval(@__MODULE__, block(cost))
    for cost in (:(ψ(1) → min), :(∫(ψ(t)) → min), :(∫(u(t)) → min))
        e = try
            run(cost)
        catch e
            e
        end
        @test e isa ParsingError
        @test any(i -> contains(i.msg, "is not a scalar"), e.issues)
    end
    qu = run(:(abs2.(ψ(1)) + ∫(2u(t)) → min))
    @test_throws DimensionMismatch mayer(qu)(nothing, ComplexF64[1, 0], nothing)
    @test_throws DimensionMismatch input_cost(qu)(0.0, [1.0, 2.0], nothing)
    qu = run(:(∫(u₁(t)^2) → min))
    l = input_cost(qu)
    @test (@inferred l(0.0, [2.0, 0.0], nothing)) === 4.0
    @test allocs(l, 0.0, [2.0, 0.0], nothing) == 0
end

@testset "a factor of a coefficient can be an array" begin
    qu = @def begin
        v ∈ R², variable
        t ∈ [0, 1], time
        ψ ∈ C², state
        u ∈ R², control
        X = [0 1; 1 0], operator
        ψ(0) == [1, 0]
        ψ̇(t) == -im * (u(t)' * u(t) * X₁ + v' * v * X₁) * ψ(t)
        ∫(u(t)' * u(t)) → min
    end
    a = zeros(length(hamiltonian_terms(qu)))
    hamiltonian_coefficients(qu)(a, 0.0, [1.0, 2.0], [0.0, 3.0])
    @test sum(a) == 14.0
    @test allocs(hamiltonian_coefficients(qu), a, 0.0, [1.0, 2.0], [0.0, 3.0]) == 0
    @test input_cost(qu)(0.0, [1.0, 2.0], [0.0, 3.0]) == 5.0
end

@testset "parts of a quantum problem on one line" begin
    W = [1.0 0.0; 0.0 2.0]
    ops = OCM.Quantum.QuantumSetters.OperatorTable(OCM.OrderedDict{Symbol,Any}(:W => W))
    @test repr(ops) == "OperatorTable(W)"
    @test repr(OCM.Quantum.InputCostTerm((t, u, v) -> u^2)) == "InputCostTerm"
end
