using OptimalControlModels.Trajectories:
    FunctionTrajectory, ConstantTrajectory, SampledTrajectory, Linear, PiecewiseConstant

# double integrator, fixed times, minimum energy
const DI = @def begin
    t ∈ [0, 1], time
    x ∈ R², state
    u ∈ R, control
    x(0) == [-1, 0]
    x(1) == [0, 0]
    ẋ(t) == [x₂(t), u(t)]
    ∫(0.5u(t)^2) → min
end

# free final time, a variable of dimension 1, maximisation
const FT = @def begin
    tf ∈ R, variable
    t ∈ [0, tf], time
    x ∈ R, state
    u ∈ R, control
    ẋ(t) == u(t)
    tf → max
end

# no control, a variable of dimension 2
const NC = @def begin
    v ∈ R², variable
    t ∈ [0, 1], time
    x ∈ R, state
    ẋ(t) == v₁ * x(t)
    x(1)^2 + v₂^2 → min
end

const G = collect(range(0.0, 1.0; length=11))
xs(g) = [(@. -1 + 3g^2 - 2g^3)'; (@. 6g - 6g^2)']

@testset "a solution gives its trajectories and the report of its producer" begin
    sol = Solution(
        DI;
        state=(G, xs(G)),
        control=t -> 6 - 12t,
        costate=t -> [12.0, 6 - 12t],
        objective=6.0,
        successful=true,
        status=:first_order,
        message="converged",
        iterations=7,
        constraints_violation=1e-9,
        infos=Dict(:solver => "any"),
    )
    @test sol isa Solution && sol isa AbstractSolution
    @test model(sol) === DI
    @test state(sol)(0.5) ≈ [-0.5, 1.5]
    @test state(sol)([0.0, 1.0]) ≈ [-1.0 0.0; 0.0 0.0]
    @test state(sol) isa SampledTrajectory
    @test control(sol)(0.25) == 3.0
    @test costate(sol)(0.5) == [12.0, 0.0]
    @test variable(sol) === nothing
    @test initial_time(sol) == 0.0 && final_time(sol) == 1.0
    @test time_grid(sol) == G
    @test objective(sol) == 6.0 && successful(sol) && status(sol) === :first_order
    @test message(sol) == "converged" && iterations(sol) == 7
    @test constraints_violation(sol) == 1e-9 && infos(sol)[:solver] == "any"
    @test costate_normalisation(sol) == -1
    @test state_dimension(sol) == 2 && control_dimension(sol) == 1
    @test variable_dimension(sol) == 0 && state_name(sol) == "x"
    @test time_name(sol) == "t" && criterion(sol) === :min
    @test has_fixed_final_time(sol)
    @test_throws DomainError state(sol)(1.5)
    @test sprint(show, sol) == "Solution(status = :first_order, objective = 6.0)"
end

@testset "defaults of the report, and absent parts" begin
    sol = Solution(DI; state=t -> [t, 1.0], control=t -> 0.0, objective=0, successful=false)
    @test status(sol) === :unknown && message(sol) == "" && iterations(sol) === nothing
    @test constraints_violation(sol) === nothing && isempty(infos(sol))
    @test costate(sol) === nothing && time_grid(sol) === nothing
    @test !successful(sol)
end

@testset "free times are read from the variable, p⁰ follows the criterion" begin
    sol = Solution(
        FT;
        state=t -> t,
        control=ConstantTrajectory(1.0),
        variable=2.0,
        objective=2.0,
        successful=true,
    )
    @test final_time(sol) == 2.0 && variable(sol) == 2.0
    @test state(sol)(2.0) == 2.0
    @test_throws DomainError state(sol)(2.5)
    @test costate_normalisation(sol) == 1
    @test costate_normalisation(
        Solution(
            FT;
            state=t -> t,
            control=t -> 1.0,
            variable=2.0,
            objective=2.0,
            successful=true,
            costate_normalisation=0,
        ),
    ) == 0
    @test_throws InconsistentSolution Solution(
        FT;
        state=t -> t,
        control=t -> 1.0,
        variable=2.0,
        objective=2.0,
        successful=true,
        costate_normalisation=-1,
    )
    # a grid that ends at tf up to rounding
    tf = 0.1 + 0.2
    s = Solution(
        FT;
        state=([0.0, tf], [0.0, tf]),
        control=t -> 1.0,
        variable=0.3,
        objective=0.3,
        successful=true,
    )
    @test state(s)(0.3) ≈ 0.3
end

@testset "a model without control takes no control, a variable of dimension 2" begin
    sol = Solution(NC; state=t -> 1.0, variable=[0.0, 1.0], objective=2.0, successful=true)
    @test control(sol) === nothing && variable(sol) == [0.0, 1.0]
    @test_throws InconsistentSolution Solution(
        NC;
        state=t -> 1.0,
        control=t -> 0.0,
        variable=[0.0, 1.0],
        objective=2.0,
        successful=true,
    )
end

@testset "every inconsistency is reported at once" begin
    e = try
        Solution(DI; state=(G, ones(3, 11)), variable=1.0, multipliers=(path=1,))
    catch e
        e
    end
    @test e isa InconsistentSolution
    reasons = [i.reason for i in e.issues]
    @test any(contains("cost is missing"), reasons)
    @test any(contains("succeeded is missing"), reasons)
    @test any(contains("has no variable"), reasons)
    @test any(contains("state has dimension 3"), reasons)
    @test any(contains("control is missing"), reasons)
    @test any(contains("no constraint of kind :path"), reasons)
    @test length(e.issues) == 6
    @test contains(sprint(showerror, e), "6 inconsistencies found")
end

@testset "grids, dimensions and the variable are checked" begin
    base = (control=t -> 0.0, objective=0.0, successful=true)
    @test_throws InconsistentSolution Solution(DI; state=([0.0, 2.0], ones(2, 2)), base...)
    @test_throws InconsistentSolution Solution(DI; state=([1.0, 0.0], ones(2, 2)), base...)
    @test_throws InconsistentSolution Solution(DI; state="x", base...)
    @test_throws InconsistentSolution Solution(DI; state=t -> 0.0, base...)
    @test_throws InconsistentSolution Solution(
        DI; state=t -> [0.0, 0.0], costate=t -> 0.0, base...
    )
    fb = (state=t -> t, control=t -> 1.0, objective=0.0, successful=true)
    @test_throws InconsistentSolution Solution(FT; fb...)                  # no variable
    @test_throws InconsistentSolution Solution(FT; variable=[2.0], fb...)  # DIM1
    @test_throws InconsistentSolution Solution(FT; variable=-1.0, fb...)   # tf < t0
    @test_throws InconsistentSolution Solution(
        NC; state=t -> 1.0, variable=[1.0], objective=0.0, successful=true
    )
end

@testset "evaluation through a solution is type-stable" begin
    sol = Solution(
        DI; state=(G, xs(G)), control=(G, collect(6 .- 12G)), objective=6.0, successful=true
    )
    X = state(sol)
    u = control(sol)
    @test @inferred(u(0.25)) == 6 - 12 * 0.2
    o = zeros(2)
    @test allocs(X, o, 0.3) == 0
    @test allocs(u, 0.3) == 0
end

# a callable object that is not a Function
struct Ramp
    a::Float64
end
(r::Ramp)(t) = r.a * t

@testset "a callable object is a function of the time" begin
    sol = Solution(
        FT; state=Ramp(2.0), control=t -> 2.0, variable=1.0, objective=1.0, successful=true
    )
    @test state(sol)(0.5) == 1.0
end

@testset "wrong inputs of the producer are reported, not thrown" begin
    base = (state=t -> [0.0, 0.0], control=t -> 0.0)
    e = try
        Solution(
            DI;
            base...,
            objective=1.0,
            successful=true,
            status="ok",
            message=1,
            iterations=7.5,
            constraints_violation="small",
            costate_normalisation=big(2)^70,
            infos=Dict("a" => 1),
            multipliers=1,
        )
    catch e
        e
    end
    @test e isa InconsistentSolution
    @test length(e.issues) == 7
    e = try
        Solution(
            DI;
            state=(G, [xs(G)[:, k] for k in eachindex(G)]),
            control=t -> 0.0,
            objective=1.0,
            successful=true,
        )
    catch e
        e
    end
    @test e isa InconsistentSolution && contains(e.issues[1].suggestion, "reduce(hcat")
    @test_throws InconsistentSolution Solution(
        DI;
        state=(Any[0.0, 1.0], ones(2, 2)),
        control=t -> 0.0,
        objective=1.0,
        successful=true,
    )
    @test_throws InconsistentSolution Solution(
        DI; state=(G, xs(G), 1), control=t -> 0.0, objective=1.0, successful=true
    )
end

# a trajectory type whose domain cannot change
struct Rigid <: OCM.Trajectories.AbstractTrajectory{2} end
OCM.Trajectories.with_domain(::Rigid, d) = throw(IncorrectArgument("rigid"))
OCM.Trajectories.domain(::Rigid) = (-Inf, Inf)

@testset "a trajectory that refuses the domain is reported" begin
    e = try
        Solution(DI; state=Rigid(), control=t -> 0.0, objective=1.0, successful=true)
    catch e
        e
    end
    @test e isa InconsistentSolution && e.issues[1].suggestion == "rigid"
end

# constraints of every kind of v0.1
const CK = @def begin
    tf ∈ R, variable
    t ∈ [0, tf], time
    x ∈ R², state
    u ∈ R, control
    x(0) == [-1, 0], start
    x₁(tf) ≤ 0, stop
    -2 ≤ x₂(t) ≤ 2, speed
    x₁(t) + u(t) ≤ 5, mixed
    -1 ≤ u(t) ≤ 1, push
    0.1 ≤ tf ≤ 10, horizon
    ẋ(t) == [x₂(t), u(t)]
    tf → min
end

function ck(; kw...)
    return Solution(
        CK;
        state=t -> [0.0, 0.0],
        control=t -> 0.0,
        variable=1.0,
        objective=1.0,
        successful=true,
        kw...,
    )
end

@testset "the shape of the multipliers follows the kind" begin
    C = OCM.Constraints
    @test C.multiplier_shape(C.PathConstraint()) isa C.PathShape
    @test C.multiplier_shape(C.BoundaryConstraint()) isa C.EndpointShape
    @test C.multiplier_shape(C.StateBox()) isa C.PathShape
    @test C.multiplier_shape(C.ControlBox()) isa C.PathShape
    @test C.multiplier_shape(C.VariableBox()) isa C.EndpointShape
end

@testset "multipliers by kind and by label, zero where not given" begin
    nb = dim_constraints(CK, :boundary)
    lb, ub = lower_bounds(constraint_block(CK, :boundary)),
    upper_bounds(constraint_block(CK, :boundary))
    eqb = lb .== ub
    λ = [eqb[i] ? Float64(i) : 0.0 for i in 1:nb]
    μ = [!eqb[i] && isfinite(ub[i]) ? 0.5 : 0.0 for i in 1:nb]
    sol = ck(;
        multipliers=(
            boundary=(upper=μ, equality=λ), path=(upper=t -> 3.0,), variable=(lower=0.25,)
        ),
    )
    @test has_multipliers(sol, :boundary) && !has_multipliers(sol, :state)
    @test_throws PreconditionError multipliers(sol, :state)
    B = multipliers(sol, :boundary)
    @test keys(B) == (:lower, :upper, :equality)
    @test B.equality == λ && B.upper == μ && B.lower == zeros(nb)
    P = multipliers(sol, :path)
    @test P.upper(0.5) == 3.0 && P.lower(0.5) == 0.0
    @test multipliers(sol, :variable) == (lower=0.25, upper=0.0, equality=0.0)
    s = multiplier(sol, :start)
    @test s.equality == λ[rows(constraint_block(CK, :boundary), :start)]
    @test multiplier(sol, :stop).upper == 0.5
    @test multiplier(sol, :mixed).upper(0.2) == 3.0
    @test multiplier(sol, :horizon).lower == 0.25
    @test_throws PreconditionError multiplier(sol, :push)
end

@testset "path multipliers on a grid, rows of one label" begin
    g = [0.0, 0.5, 1.0]
    ns = dim_constraints(CK, :state)
    sol = ck(;
        multipliers=(
            state=(upper=(g, ns == 1 ? [0.0, 1.0, 2.0] : repeat([0.0 1.0 2.0], ns)),),
        ),
    )
    S = multipliers(sol, :state)
    @test S.upper(0.75) == (ns == 1 ? 1.0 : fill(1.0, ns))   # piecewise constant
    m = multiplier(sol, :speed)
    @test m.upper(0.75) == 1.0
end

@testset "wrong multipliers are reported with the other problems" begin
    e = try
        ck(;
            objective=nothing,
            multipliers=(
                boundary=(lower=ones(dim_constraints(CK, :boundary)),),  # equality rows
                path=(equality=t -> 1.0,),                               # inequality row
                variable=(lower=[1.0, 2.0],),                            # one row
                state=(upper=1,),                                        # not a trajectory
                bogus=(lower=1.0,),                                      # no such kind
                control=(sides=1.0,),                                    # no such part
            ),
        )
    catch e
        e
    end
    @test e isa InconsistentSolution
    reasons = [i.reason for i in e.issues]
    @test any(contains("lower multipliers of :boundary are not zero"), reasons)
    @test any(contains("equality multipliers of :path are not zero"), reasons)
    @test any(contains("multipliers of :variable have the wrong shape"), reasons)
    @test any(contains("multipliers of :state is not a trajectory"), reasons)
    @test any(contains("no constraint of kind :bogus"), reasons)
    @test any(contains("multipliers of :control are not a NamedTuple"), reasons)
    @test any(contains("cost is not a real"), reasons)
    @test_throws InconsistentSolution ck(; multipliers=1)
    # an infinite bound has a zero multiplier
    @test_throws InconsistentSolution ck(; multipliers=(path=(lower=t -> 1.0,),))
end

@testset "a selected trajectory gives the rows of its parent" begin
    X = FunctionTrajectory(t -> [t, 2t, 3t], 3)
    S = OCM.Trajectories.SelectedTrajectory(X, [3, 1])
    @test S(1.0) == [3.0, 1.0] && dimension(S) == 2
    s = OCM.Trajectories.SelectedTrajectory(X, [2])
    @test s(1.0) == 2.0 && s([1.0, 2.0]) == [2.0, 4.0]
    @test_throws IncorrectArgument OCM.Trajectories.SelectedTrajectory(X, [4])
    @test_throws IncorrectArgument OCM.Trajectories.SelectedTrajectory(
        FunctionTrajectory(sin, 1), [1]
    )
    D = OCM.Trajectories.with_domain(S, (0.0, 1.0))
    @test_throws DomainError D(2.0)
end

@testset "domains, bad times and zeros are checked as well with multipliers" begin
    # free final time before t0, with a path kind whose parts are left out: reported
    @test_throws InconsistentSolution ck(;
        variable=-1.0, multipliers=(path=(upper=t -> 1.0,),)
    )
    # a trajectory on a domain that does not contain [t0, tf]
    @test_throws InconsistentSolution ck(;
        state=FunctionTrajectory(t -> [0.0, 0.0], 2; domain=(0.0, 0.5))
    )
    # zero at t0 but not later, where it must be zero (infinite lower bound)
    @test_throws InconsistentSolution ck(; multipliers=(path=(lower=t -> t,),))
    # the kinds of the quantum models say their shape
    QC = OCM.Quantum.QuantumConstraints
    @test OCM.Constraints.multiplier_shape(QC.InputConstraint()) isa
        OCM.Constraints.PathShape
    @test OCM.Constraints.multiplier_shape(QC.StaticConstraint()) isa
        OCM.Constraints.EndpointShape
end

@testset "the violation of the constraints is computed on request" begin
    g = [0.0, 0.5, 1.0]
    sol = ck(; control=t -> 2.5)
    @test constraints_violation(sol) === nothing            # as reported
    @test constraints_violation(sol, :start) == 1.0         # x(0) = [0, 0], not [-1, 0]
    @test constraints_violation(sol, :stop) == 0.0
    @test constraints_violation(sol, :horizon) == 0.0
    @test_throws PreconditionError constraints_violation(sol, :push)   # no grid
    @test constraints_violation(sol, :push; grid=g) == 1.5
    @test constraints_violation(sol, :mixed; grid=g) == 0.0
    @test constraints_violation(sol; grid=g) == 1.5         # the largest
    # the grid of the state by default
    S = ck(; state=(g, [-1.0 0.0 0.0; 0.0 3.0 0.0]), control=t -> 0.0)
    @test constraints_violation(S, :speed) == 1.0           # x₂ = 3 > 2 at 0.5
    @test constraints_violation(S, :start) == 0.0
    @test constraints_violation(S; grid=g) == 1.0
    @test_throws PreconditionError constraints_violation(S, :nolabel)
end

const TK = OCM.TestKit

@testset "the exact solutions pass the checker, perturbed ones do not" begin
    grids = (
        double_integrator_energy=range(0, 1; length=21),
        double_integrator_time=range(0, 2; length=40),   # not near the switch at 1
        linear_max=range(0, 1; length=11),
    )
    @test Set(TK.exact_solutions()) == Set(keys(grids))
    for name in TK.exact_solutions()
        sol = TK.exact_solution(name)
        issues = TK.check_solution(sol; grid=grids[name])
        isempty(issues) || @info name issues
        @test isempty(issues)
        @test isempty(TK.check_problem(TK.problem(name)))
    end
    @test_throws IncorrectArgument TK.exact_solution(:goddard)
    # perturbed: the costate of the wrong sign (as with p⁰ of the wrong sign)
    S = TK.exact_solution(:double_integrator_energy)
    g = range(0, 1; length=21)
    bad = Solution(
        model(S);
        state=state(S),
        control=control(S),
        costate=t -> -costate(S)(t),
        objective=6.0,
        successful=true,
        multipliers=(boundary=multipliers(S, :boundary),),
    )
    reasons = [i.reason for i in TK.check_solution(bad; grid=g)]
    @test any(contains("stationarity"), reasons)
    @test any(contains("transversality"), reasons)
    L = TK.exact_solution(:linear_max)
    flip = Solution(
        model(L);
        state=state(L),
        control=control(L),
        costate=costate(L),
        objective=1.0,
        successful=true,
        multipliers=(boundary=(equality=-1.0,), control=(lower=t -> 1.0,)),
    )
    reasons = [i.reason for i in TK.check_solution(flip; grid=range(0, 1; length=11))]
    @test any(contains("complementarity of :u_box"), reasons)
    @test any(contains("stationarity"), reasons)
    # a wrong state: the dynamics and the constraints
    wrong = Solution(
        model(L); state=t -> 2t, control=control(L), objective=1.0, successful=true
    )
    reasons = [i.reason for i in TK.check_solution(wrong; grid=range(0, 1; length=11))]
    @test any(contains("the dynamics"), reasons)
    # no grid
    @test !isempty(TK.check_solution(L))
    # a NaN fails
    nan = Solution(
        model(L);
        state=state(L),
        control=control(L),
        costate=t -> NaN,
        objective=1.0,
        successful=true,
        multipliers=(boundary=(equality=-1.0,), control=(upper=t -> 1.0,)),
    )
    @test !isempty(TK.check_solution(nan; grid=range(0, 1; length=11)))
end

# a trajectory type of a producer: a polynomial of degree 1 on its domain
struct Affine <: OCM.Trajectories.AbstractTrajectory{2}
    a::Vector{Float64}
    b::Vector{Float64}
    domain::Tuple{Float64,Float64}
end
OCM.Trajectories.value_at(X::Affine, t) = X.a .+ t .* X.b
OCM.Trajectories.with_domain(X::Affine, d) = Affine(X.a, X.b, Float64.(d))

@testset "a trajectory type of a producer, with value_at and with_domain" begin
    X = Affine([1.0, 2.0], [1.0, -1.0], (-Inf, Inf))
    sol = ck(; state=X, control=t -> 0.0)
    @test state(sol)(0.5) == [1.5, 1.5]
    @test state(sol)([0.0, 1.0]) == [1.0 2.0; 2.0 1.0]
    out = zeros(2)
    @test state(sol)(out, 0.25) === out && out == [1.25, 1.75]
    @test_throws DomainError state(sol)(2.0)
end
