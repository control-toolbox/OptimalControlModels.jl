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
    reasons = [i.msg for i in e.issues]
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
struct Rigid <: OCM.Trajectories.AbstractTrajectory{(2,)} end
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

@testset "multipliers by kind and by label" begin
    nb = dim_constraints(CK, :boundary)
    start, stop = (rows(constraint_block(CK, :boundary), l) for l in (:start, :stop))
    ν = zeros(nb)
    ν[start] = [1.0, -2.0]
    ν[stop] .= 0.5
    sol = ck(; multipliers=(boundary=ν, path=t -> 3.0, variable=-0.25))
    @test has_multipliers(sol, :boundary) && !has_multipliers(sol, :state)
    @test_throws PreconditionError multipliers(sol, :state)
    @test multipliers(sol, :boundary) == ν
    @test multipliers(sol, :path)(0.5) == 3.0
    @test multipliers(sol, :variable) === -0.25
    @test multiplier(sol, :start) == [1.0, -2.0]
    @test multiplier(sol, :stop) == 0.5
    @test multiplier(sol, :mixed)(0.2) == 3.0
    @test multiplier(sol, :horizon) == -0.25
    @test_throws PreconditionError multiplier(sol, :push)
end

@testset "path multipliers on a grid, rows of one label" begin
    g = [0.0, 0.5, 1.0]
    sol = ck(; multipliers=(state=(g, [0.0, 1.0, -2.0]),))
    @test multipliers(sol, :state)(0.75) == 1.0              # piecewise constant
    @test multiplier(sol, :speed)(0.75) == 1.0 && multiplier(sol, :speed)(1.0) == -2.0
end

@testset "0 for the multipliers of a kind that are all zero" begin
    sol = ck(; multipliers=(boundary=0, path=0, variable=0, control=0.0))
    @test multipliers(sol, :boundary) == zeros(dim_constraints(CK, :boundary))
    @test multiplier(sol, :start) == [0.0, 0.0] && multiplier(sol, :stop) == 0.0
    @test multipliers(sol, :path)(0.3) === 0.0 && multipliers(sol, :control)(0.3) === 0.0
    @test multipliers(sol, :variable) === 0.0
    # several rows along the time
    ocp = @def begin
        t ∈ [0, 1], time
        x ∈ R², state
        u ∈ R, control
        [0, 0] ≤ x(t) ≤ [1, 1], box
        ẋ(t) == [x₂(t), u(t)]
        ∫(u(t)^2) → min
    end
    zero_box(ocp) = Solution(
        ocp;
        state=t -> [0.0, 0.0],
        control=t -> 0.0,
        objective=0.0,
        successful=true,
        multipliers=(state=0,),
    )
    sol = @inferred zero_box(ocp)
    @test multipliers(sol, :state)(0.3) == [0.0, 0.0]
    @test multiplier(sol, :box)(0.3) == [0.0, 0.0]
end

@testset "wrong multipliers are reported with the other problems" begin
    e = try
        ck(;
            objective=nothing,
            multipliers=(
                boundary=1.0,                           # a number for several rows
                path=t -> [1.0, 2.0],                   # one row
                variable=[1.0, 2.0],                    # one row
                state=1,                                # not a trajectory
                bogus=1.0,                              # no such kind
                control=(upper=t -> 1.0,),              # the parts of v0.3
            ),
        )
    catch e
        e
    end
    @test e isa InconsistentSolution
    reasons = [i.msg for i in e.issues]
    @test any(contains("multipliers of :boundary have the wrong shape"), reasons)
    @test any(contains("value of the multipliers of :path at t0 has the wrong"), reasons)
    @test any(contains("multipliers of :variable have the wrong shape"), reasons)
    @test any(contains("multipliers of :state is not a trajectory"), reasons)
    @test any(contains("no constraint of kind :bogus"), reasons)
    @test any(contains("cost is not a real"), reasons)
    k = findfirst(contains("multipliers of :control are a NamedTuple"), reasons)
    @test k !== nothing && contains(e.issues[k].suggestion, "upper - lower")
    @test_throws InconsistentSolution ck(; multipliers=1)
    # the former zero
    @test_throws InconsistentSolution ck(; multipliers=(path=(;),))
end

# rows of every type: two-sided, upper bound only, equality, free
const MIXED = let pre = PreModel()
    time!(pre; t0=0, tf=1)
    state!(pre, 4)
    control!(pre, 1)
    dynamics!(pre, (r, t, x, u, v) -> (r.=0; nothing))
    objective!(pre, :min; lagrange=(t, x, u, v) -> u^2)
    time_dependence!(pre; autonomous=true)
    constraint!(pre, :state; lb=[0, -Inf, 1, -Inf], ub=[1, 2, 1, Inf], label=:rows)
    constraint!(
        pre,
        :boundary;
        f=(r, x0, xf, v) -> (r.=x0; nothing),
        lb=[0, -Inf, 1, -Inf],
        ub=[1, 2, 1, Inf],
        label=:ends,
    )
    build(pre)
end

@testset "a row without a finite bound has a zero multiplier" begin
    mixed(; kw...) = Solution(
        MIXED;
        state=t -> [0.0, 0.0, 1.0, 0.0],
        control=t -> 0.0,
        objective=0.0,
        successful=true,
        multipliers=values(kw),
    )
    sol = mixed(; state=t -> [-1.0, 2.0, -3.0, 0.0], boundary=[-1, 2, -3, 0])
    @test multiplier(sol, :rows)(0.5) == [-1.0, 2.0, -3.0, 0.0]
    @test multiplier(sol, :ends) == [-1.0, 2.0, -3.0, 0.0]
    g = [0.0, 0.5, 1.0]
    for bad in (
        (state=t -> [0.0, 0.0, 0.0, 1.0],),
        (state=t -> [0.0, 0.0, 0.0, t],),                    # zero at t0 but not later
        (state=(g, [zeros(3, 3); 0.0 0.0 1.0]),),
        (boundary=[0.0, 0.0, 0.0, 1.0],),
    )
        e = try
            mixed(; bad...)
        catch e
            e
        end
        @test e isa InconsistentSolution && contains(only(e.issues).msg, "not zero where")
    end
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
    for (r, got) in (([3, 4], "[3, 4]"), (Int[], "[]"))
        e = try
            OCM.Trajectories.SelectedTrajectory(X, r)
        catch err
            err
        end
        @test e isa IncorrectArgument && e.got == got
    end
    D = OCM.Trajectories.with_domain(S, (0.0, 1.0))
    @test_throws DomainError D(2.0)
end

@testset "domains, bad times and zeros are checked as well with multipliers" begin
    # free final time before t0, with a zero path kind: reported
    @test_throws InconsistentSolution ck(;
        variable=-1.0, multipliers=(path=0, control=t -> 1.0)
    )
    # a trajectory on a domain that does not contain [t0, tf]
    @test_throws InconsistentSolution ck(;
        state=FunctionTrajectory(t -> [0.0, 0.0], 2; domain=(0.0, 0.5))
    )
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
    @test computed_violation(sol, :start) == 1.0         # x(0) = [0, 0], not [-1, 0]
    @test computed_violation(sol, :stop) == 0.0
    @test computed_violation(sol, :horizon) == 0.0
    @test_throws PreconditionError computed_violation(sol, :push)   # no grid
    @test computed_violation(sol, :push; grid=g) == 1.5
    @test computed_violation(sol, :mixed; grid=g) == 0.0
    @test computed_violation(sol; grid=g) == 1.5         # the largest
    # the grid of the state by default
    S = ck(; state=(g, [-1.0 0.0 0.0; 0.0 3.0 0.0]), control=t -> 0.0)
    @test computed_violation(S, :speed) == 1.0           # x₂ = 3 > 2 at 0.5
    @test computed_violation(S, :start) == 0.0
    @test computed_violation(S; grid=g) == 1.0
    # that of all the constraints, block by block, is the largest one of the labels
    for s in (sol, S, ck(; variable=3.0), ck(; state=t -> [2t, 9t], control=t -> -7.0 + t))
        ls = OCM.Models.constraint_labels(model(s))
        @test OCM.Solutions._violation_of_blocks(s, g) isa Float64
        @test computed_violation(s; grid=g) ==
            maximum(l -> computed_violation(s, l; grid=g), ls)
        # that of a label, from its rows in the block, is that of its declaration
        for l in ls
            viol = computed_violation(s, l; grid=g)
            @test viol === OCM.Solutions._declared_violation(s, l, g)
        end
    end
    # Julia 1.10 does not find its type
    if VERSION ≥ v"1.12"
        @test @inferred(computed_violation(sol, :mixed; grid=g)) === 0.0
        @test @inferred(computed_violation(sol; grid=g)) === 1.5
    end
    # the function of the label only is called
    pre = PreModel()
    time!(pre; t0=0, tf=1)
    state!(pre, 1)
    dynamics!(pre, (dx, t, x, u, v) -> (dx[1]=x; nothing))
    objective!(pre, :min; mayer=(x0, xf, v) -> xf)
    constraint!(pre, :path; f=(c, t, x, u, v) -> (c[1]=x; nothing), ub=0, label=:good)
    constraint!(pre, :path; f=(c, t, x, u, v) -> error("no value"), ub=0, label=:bad)
    time_dependence!(pre; autonomous=true)
    s = Solution(build(pre); state=t -> 1.0 + t, objective=2.0, successful=true)
    @test computed_violation(s, :good; grid=g) == 2.0
    @test_throws ErrorException computed_violation(s, :bad; grid=g)
    @test_throws ErrorException computed_violation(s; grid=g)
    @test_throws PreconditionError computed_violation(S, :nolabel)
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
    reasons = [i.msg for i in TK.check_solution(bad; grid=g)]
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
        multipliers=(boundary=1.0, control=t -> -1.0),
    )
    reasons = [i.msg for i in TK.check_solution(flip; grid=range(0, 1; length=11))]
    @test any(contains("complementarity of :u_box"), reasons)
    @test any(contains("stationarity"), reasons)
    # a wrong state: the dynamics and the constraints
    wrong = Solution(
        model(L); state=t -> 2t, control=control(L), objective=1.0, successful=true
    )
    reasons = [i.msg for i in TK.check_solution(wrong; grid=range(0, 1; length=11))]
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
        multipliers=(boundary=1.0, control=t -> 1.0),
    )
    @test !isempty(TK.check_solution(nan; grid=range(0, 1; length=11)))
end

# a trajectory type of a producer: a polynomial of degree 1 on its domain
struct Affine <: OCM.Trajectories.AbstractTrajectory{(2,)}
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

fails(sol; kw...) = [i.msg for i in TK.check_solution(sol; kw...)]
has(rs, what) = any(contains(what), rs)

# the solution `s` with some of its parts changed
function changed(s; kw...)
    kinds = filter(k -> has_multipliers(s, k), collect(constraint_kinds(model(s))))
    parts = (
        state=state(s),
        control=control(s),
        variable=variable(s),
        costate=costate(s),
        costate_normalisation=costate_normalisation(s),
        objective=objective(s),
        successful=true,
        multipliers=NamedTuple(k => multipliers(s, k) for k in kinds),
    )
    return Solution(model(s); merge(parts, values(kw))...)
end

@testset "the checker: the condition on a free time, and non-triviality" begin
    s = TK.exact_solution(:double_integrator_time)
    g = range(0, 2; length=40)
    @test isempty(fails(s; grid=g))
    # twice the optimal time, with a zero costate
    a = 0.25
    x(t) =
        if t ≤ 2
            [-1 + a * t^2 / 2, a * t]
        else
            [-0.5 + a * (4(t - 2) - (t^2 - 4) / 2), a * (4 - t)]
        end
    none = (boundary=0, control=0, variable=0)
    slow = changed(
        s;
        state=x,
        control=t -> t < 2 ? a : -a,
        variable=4.0,
        costate=t -> [0.0, 0.0],
        multipliers=none,
    )
    rs = fails(slow; grid=[0.5, 1.0, 1.5, 2.5, 3.0, 3.5])
    @test length(rs) == 1 && has(rs, "the condition on the variable")
    # the costate and the multipliers of another scale, as without the division by the step
    k = 1000
    B, C = multipliers(s, :boundary), multipliers(s, :control)
    scaled = changed(
        s;
        costate=t -> k * costate(s)(t),
        multipliers=(boundary=k * B, control=t -> k * C(t), variable=0),
    )
    @test fails(scaled; grid=g) |>
        rs -> length(rs) == 1 && has(rs, "condition on the variable")
    # declared abnormal
    @test has(
        fails(changed(s; costate_normalisation=0); grid=g), "condition on the variable"
    )
    # p⁰ = 0 and nothing else: any trajectory passes the other conditions
    e = TK.exact_solution(:double_integrator_energy)
    trivial = changed(
        e; costate_normalisation=0, costate=t -> [0.0, 0.0], multipliers=(boundary=0,)
    )
    rs = fails(trivial; grid=range(0, 1; length=11))
    @test length(rs) == 1 && has(rs, "are all zero")
end

@testset "the checker: the condition on a parameter, and on a free initial time" begin
    # the parameter acts from t = 0.37 on: the integral of ∂H/∂v has a jump
    a(t) = t < 0.37 ? 0.0 : 1.0
    ocp = @def begin
        v ∈ R, variable
        t ∈ [0, 1], time
        x ∈ R, state
        u ∈ R, control
        x(0) == 0
        x(1) == 1
        ẋ(t) == u(t) + a(t) * v
        0.5v^2 + ∫(0.5u(t)^2) → min
    end
    function split(v)       # u = p is constant, the boundary conditions hold
        p = 1 - 0.63v
        return Solution(
            ocp;
            state=t -> p * t + max(t - 0.37, 0.0) * v,
            control=t -> p,
            variable=v,
            costate=t -> p,
            objective=v^2 / 2 + p^2 / 2,
            successful=true,
            multipliers=(boundary=[p, -p],),
        )
    end
    g = range(0, 1; length=11)
    @test isempty(fails(split(0.63 / (1 + 0.63^2)); grid=g))
    rs = fails(split(0.3); grid=g)
    @test length(rs) == 1 && has(rs, "the condition on the variable")
    # an integral that is not accurate is said so
    wild = @def begin
        v ∈ R, variable
        t ∈ [0, 1], time
        x ∈ R, state
        u ∈ R, control
        x(0) == 0
        ẋ(t) == u(t)
        ∫(0.5u(t)^2 + v * sin(1e7 * t^2)) → min
    end
    w = Solution(
        wild;
        state=t -> 0.0,
        control=t -> 0.0,
        variable=0.0,
        costate=t -> 0.0,
        objective=0.0,
        successful=true,
        multipliers=(boundary=0,),
    )
    @test has(fails(w; grid=g), "is not checked: the integral")
    # the latest departure
    late = @def begin
        t0 ∈ R, variable
        t ∈ [t0, 0], time
        x ∈ R, state
        u ∈ R, control
        x(t0) == 0
        x(0) == 1
        -1 ≤ u(t) ≤ 1
        ẋ(t) == u(t)
        t0 → max
    end
    depart(p) = Solution(
        late;
        state=t -> 1.0 + t,
        control=t -> 1.0,
        variable=-1.0,
        costate=t -> p,
        objective=-1.0,
        successful=true,
        multipliers=(boundary=[p, -p], control=t -> p),
    )
    @test isempty(fails(depart(1.0); grid=range(-1, 0; length=11)))
    @test has(fails(depart(2.0); grid=range(-1, 0; length=11)), "condition on the variable")
end

@testset "the checker: the step follows the horizon" begin
    # x' = u, min ∫ u²/2 from x(a) = 0 to x(b) = 1
    function line(a, b; u=1 / (b - a))
        ocp = @def begin
            t ∈ [a, b], time
            x ∈ R, state
            u ∈ R, control
            x(a) == 0
            x(b) == 1
            ẋ(t) == u(t)
            ∫(0.5u(t)^2) → min
        end
        p = 1 / (b - a)
        return Solution(
            ocp;
            state=t -> (t - a) / (b - a),
            control=t -> u,
            costate=t -> p,
            objective=p / 2,
            successful=true,
            multipliers=(boundary=[p, -p],),
        )
    end
    for (a, b) in ((0.0, 1.0), (0.0, 1e-6), (0.0, 1e6), (1e6, 1e6 + 1), (-1e-9, 1e-9))
        g = range(a, b; length=11)
        @test isempty(fails(line(a, b); grid=g))
        @test has(fails(line(a, b; u=0.0); grid=g), "the dynamics")
        @test has(fails(line(a, b; u=0.0); grid=[a, b]), "the dynamics")    # one-sided
    end
    @test has(fails(line(0.0, 1.0); grid=Float64[]), "no point of the grid")
    # a short time scale
    ω = 1e5
    fast = @def begin
        t ∈ [0, 1e-4], time
        x ∈ R, state
        u ∈ R, control
        x(0) == 1
        ẋ(t) == ω * x(t) + u(t)
        ∫(0.5u(t)^2) → min
    end
    s = Solution(
        fast;
        state=t -> exp(ω * t),
        control=t -> 0.0,
        costate=t -> 0.0,
        objective=0.0,
        successful=true,
        multipliers=(boundary=0,),
    )
    @test isempty(fails(s; grid=range(0, 1e-4; length=21)))
end

# each problem is solved by u = 1 or u = 0, and its multipliers are known by hand
@testset "the checker: the sign of the multipliers, for each type of row" begin
    g = range(0, 1; length=11)
    solved(ocp, u, p, multipliers) = Solution(
        ocp;
        state=t -> u * t,
        control=t -> u,
        costate=t -> p,
        objective=0.0,
        successful=true,
        multipliers,
    )
    # an equality and a constraint at the final time, active, for both criteria
    least = @def begin
        t ∈ [0, 1], time
        x ∈ R, state
        u ∈ R, control
        x(0) == 0, start
        x(1) ≥ 1, stop
        ẋ(t) == u(t)
        ∫(0.5u(t)^2) → min
    end
    most = @def begin
        t ∈ [0, 1], time
        x ∈ R, state
        u ∈ R, control
        x(0) == 0, start
        x(1) ≥ 1, stop
        ẋ(t) == u(t)
        -∫(0.5u(t)^2) → max
    end
    for ocp in (least, most)
        @test isempty(fails(solved(ocp, 1.0, 1.0, (boundary=[1, 1],)); grid=g))
        rs = fails(solved(ocp, 1.0, 1.0, (boundary=[-1, 1],)); grid=g)
        @test length(rs) == 1 && has(rs, "transversality at t0")
        rs = fails(solved(ocp, 1.0, 1.0, (boundary=[1, -1],)); grid=g)
        @test has(rs, "sign of the multipliers of :stop") && has(rs, "transversality at tf")
    end
    # the same constraint, written with an upper bound: the same multiplier
    written = @def begin
        t ∈ [0, 1], time
        x ∈ R, state
        u ∈ R, control
        x(0) == 0, start
        -x(1) ≤ -1, stop
        ẋ(t) == u(t)
        ∫(0.5u(t)^2) → min
    end
    @test isempty(fails(solved(written, 1.0, 1.0, (boundary=[1, 1],)); grid=g))
    # two finite bounds at the final time: the lower one is active, then the upper one
    above = @def begin
        t ∈ [0, 1], time
        x ∈ R, state
        u ∈ R, control
        x(0) == 0, start
        1 ≤ x(1) ≤ 2, stop
        ẋ(t) == u(t)
        ∫(0.5u(t)^2) → min
    end
    below = @def begin
        t ∈ [0, 1], time
        x ∈ R, state
        u ∈ R, control
        x(0) == 0, start
        0 ≤ x(1) ≤ 1, stop
        ẋ(t) == u(t)
        -2x(1) + ∫(0.5u(t)^2) → min
    end
    for (ocp, y) in ((above, -1), (below, 1))
        @test isempty(fails(solved(ocp, 1.0, 1.0, (boundary=[1, y],)); grid=g))
        rs = fails(solved(ocp, 1.0, 1.0, (boundary=[1, -y],)); grid=g)
        @test has(rs, "complementarity of :stop") && has(rs, "transversality at tf")
    end
    # a box and the same constraint written on an expression
    low = @def begin
        t ∈ [0, 1], time
        x ∈ R, state
        u ∈ R, control
        x(0) == 0, start
        0 ≤ u(t) ≤ 1, box
        ẋ(t) == u(t)
        ∫(u(t)) → min
    end
    high = @def begin
        t ∈ [0, 1], time
        x ∈ R, state
        u ∈ R, control
        x(0) == 0, start
        0 ≤ u(t) ≤ 1, box
        ẋ(t) == u(t)
        ∫(u(t)) → max
    end
    mixed = @def begin
        t ∈ [0, 1], time
        x ∈ R, state
        u ∈ R, control
        x(0) == 0, start
        0 ≤ u(t) + 0 * x(t) ≤ 1, box
        ẋ(t) == u(t)
        ∫(u(t)) → max
    end
    for (ocp, kind, u, y) in
        ((low, :control, 0.0, -1.0), (high, :control, 1.0, 1.0), (mixed, :path, 1.0, 1.0))
        with(y) = NamedTuple{(:boundary, kind)}((0, t -> y))
        @test isempty(fails(solved(ocp, u, 0.0, with(y)); grid=g))
        rs = fails(solved(ocp, u, 0.0, with(-y)); grid=g)
        @test has(rs, "complementarity of :box") && has(rs, "stationarity")
    end
end

@testset "the checker: boxes of two labels are one row with two bounds" begin
    merged = @test_logs (:warn,) match_mode = :any @def begin
        t ∈ [0, 1], time
        x ∈ R, state
        u ∈ R, control
        x(0) == 0, start
        u(t) ≥ 0, low
        u(t) ≤ 1, high
        ẋ(t) == u(t)
        ∫(u(t)) → min
    end
    apart = @def begin
        t ∈ [0, 1], time
        x ∈ R, state
        u ∈ R, control
        x(0) == 0, start
        u(t) + 0 * x(t) ≥ 0, low
        u(t) + 0 * x(t) ≤ 1, high
        ẋ(t) == u(t)
        ∫(u(t)) → min
    end
    zero_control(ocp, multipliers) = Solution(
        ocp;
        state=t -> 0.0,
        control=t -> 0.0,
        costate=t -> 0.0,
        objective=0.0,
        successful=true,
        multipliers,
    )
    g = range(0, 1; length=11)
    s = zero_control(merged, (boundary=0, control=t -> -1.0))
    @test isempty(fails(s; grid=g))
    @test multiplier(s, :low)(0.5) == multiplier(s, :high)(0.5) == -1.0
    # constraints that are not merged: two rows, with non-negative multipliers
    s = zero_control(apart, (boundary=0, path=t -> [1.0, 0.0]))
    @test isempty(fails(s; grid=g))
    @test multiplier(s, :low)(0.5) == 1.0 && multiplier(s, :high)(0.5) == 0.0
end

# minimise ∫ (u²/2 - x) with x' = u, x(0) = 0 and x ≤ 1: the bound is active from √2 on
@testset "the checker: multipliers that are not given" begin
    ocp = @def begin
        t ∈ [0, 2], time
        x ∈ R, state
        u ∈ R, control
        x(0) == 0, start
        x(t) ≤ 1, top
        ẋ(t) == u(t)
        ∫(0.5u(t)^2 - x(t)) → min
    end
    c = sqrt(2)
    active(multipliers) = Solution(
        ocp;
        state=t -> t ≤ c ? c * t - t^2 / 2 : 1.0,
        control=t -> max(c - t, 0.0),
        costate=t -> max(c - t, 0.0),
        objective=2c / 3 - 2,
        successful=true,
        multipliers,
    )
    top, start = t -> t < c ? 0.0 : 1.0, c
    g = range(0, 2; length=41)
    @test isempty(fails(active((state=top, boundary=start)); grid=g))
    # not given: said so, and no condition fails
    rs = fails(active((;)); grid=g)
    @test length(rs) == 2 && all(contains("were not given"), rs)
    rs = fails(active((state=top,)); grid=g)
    @test length(rs) == 1 &&
        has(rs, "the multipliers of :boundary were not given: the transv")
    # given as zero: they are checked
    rs = fails(active((state=0, boundary=start)); grid=g)
    @test length(rs) == 1 && has(rs, "the costate equation fails")
    # the conditions that do not need them are checked: here the stationarity
    half = changed(active((;)); control=t -> max(c - t, 0.0) / 2)
    @test has(fails(half; grid=g), "the stationarity in the control fails")
end

@testset "the checker: errors are relative to the size of the terms" begin
    k = 1e8
    ocp = @def begin
        t ∈ [0, 1], time
        x ∈ R², state
        u ∈ R, control
        x(0) == [-1, 0]
        x(1) == [0, 0]
        ẋ(t) == [x₂(t), u(t)]
        ∫(0.5k * u(t)^2) → min
    end
    s = TK.exact_solution(:double_integrator_energy)
    big(ϵ) = Solution(
        ocp;
        state=state(s),
        control=control(s),
        costate=t -> k * costate(s)(t) .* (1 + ϵ),
        objective=6k,
        successful=true,
        multipliers=(boundary=k * [12.0, 6.0, -12.0, 6.0],),
    )
    g = range(0, 1; length=21)
    @test isempty(fails(big(0); grid=g))
    @test has(fails(big(1e-4); grid=g), "stationarity")
end

# a subtype of AbstractSolution with the fields of a Solution, and one that wraps it
struct WithStructure{S} <: AbstractSolution
    model
    state
    control
    variable
    costate
    multipliers
    times
    costate_normalisation::Int
    objective::Float64
    iterations
    status::Symbol
    message::String
    successful::Bool
    constraints_violation
    infos::Dict{Symbol,Any}
    structure::S
end

@testset "the getters, the display and the checker take a subtype of AbstractSolution" begin
    s = TK.exact_solution(:double_integrator_time)
    w = WithStructure((getfield(s, f) for f in fieldnames(typeof(s)))..., "bang-bang")
    for f in (
        model,
        state,
        control,
        variable,
        costate,
        costate_normalisation,
        initial_time,
        final_time,
        time_grid,
        objective,
        iterations,
        status,
        message,
        successful,
        infos,
        constraints_violation,
        state_dimension,
        state_name,
        criterion,
    )
        @test f(w) === f(s)
    end
    @test has_multipliers(w, :control) &&
        multipliers(w, :control) === multipliers(s, :control)
    @test multiplier(w, :control_1) === multiplier(s, :control_1)
    g = range(0, 2; length=40)
    @test computed_violation(w; grid=g) == computed_violation(s; grid=g)
    @test isempty(fails(w; grid=g))
    @test startswith(sprint(show, w), "WithStructure(status")
    text(x) = sprint(show, MIME"text/plain"(), x)
    @test text(w) == replace(text(s), "Solution" => "WithStructure")
end

@testset "the values of a real problem are real" begin
    L = model(TK.exact_solution(:linear_max))
    ok = (state=t -> float(t), control=t -> 1.0, objective=1.0, successful=true)
    reported(; kw...) =
        try
            Solution(L; merge(ok, values(kw))...)
            String[]
        catch e
            e isa InconsistentSolution || rethrow()
            [i.msg for i in e.issues]
        end
    @test isempty(reported())
    @test has(reported(; state=t -> t + 0im), "the state are not real")
    @test has(reported(; control=t -> 1.0 + 0im), "the control are not real")
    @test has(reported(; costate=t -> 1.0im), "the costate are not real")
    @test has(reported(; state=([0, 1], [0im, 1])), "the state are not real")
    @test has(reported(; multipliers=(control=t -> 1im,)), "are not real")
    @test has(reported(; multipliers=(boundary=1im,)), "wrong shape")
end

@testset "the violation reported, and the one computed" begin
    bad = ck(; state=t -> [5.0, 5.0], constraints_violation=0.0)
    @test constraints_violation(bad) == 0.0
    @test computed_violation(bad; grid=[0.5]) == 6.0
    # the state has no grid: an error, never the value reported
    @test_throws PreconditionError computed_violation(bad; grid=time_grid(bad))
    @test_throws PreconditionError computed_violation(bad)
    @test_throws MethodError constraints_violation(bad; grid=[0.5])
end

# a trajectory whose domain cannot be read
struct BadDomain <: OCM.Trajectories.AbstractTrajectory{(2,)} end
OCM.Trajectories.domain(::BadDomain) = throw(IncorrectArgument("no grid"; got="0 points"))
# a trajectory that cannot be put on [t0, tf], with an error of its own
struct FixedDomain <: OCM.Trajectories.AbstractTrajectory{(2,)} end
OCM.Trajectories.domain(::FixedDomain) = (-1.0, 2.0)
OCM.Trajectories.with_domain(::FixedDomain, d) = error("no restriction")
struct NoDomain <: OCM.Trajectories.AbstractTrajectory{(2,)} end
OCM.Trajectories.value_at(::NoDomain, t) = [0.0, 0.0]
struct OldSize <: OCM.Trajectories.AbstractTrajectory{2} end

@testset "messages on the inputs of the producer" begin
    ok = (state=t -> [0.0, 0.0], control=t -> 0.0, objective=1.0, successful=true)
    only_issue(; kw...) =
        try
            Solution(DI; merge(ok, values(kw))...)
            nothing
        catch e
            e isa InconsistentSolution || rethrow()
            only(e.issues)
        end
    @test contains(only_issue(; iterations=big(10)^30).msg, "number of iterations")
    @test contains(only_issue(; state=NoDomain()).msg, "does not define domain(X)")
    @test only_issue(; state=BadDomain()).msg ==
        "the domain of the state cannot be read: IncorrectArgument: no grid; got: 0 points"
    i = only_issue(; state=FixedDomain())
    @test contains(i.msg, "is not defined on [t0, tf]") && i.suggestion == "no restriction"
    @test contains(only_issue(; state=OldSize()).suggestion, "AbstractTrajectory{(2,)}")
    @test only_issue(; costate_normalisation=-1.0) === nothing      # a real number is taken
    i = only_issue(; costate_normalisation=-2)
    @test contains(i.msg, "is not 0 or -1") && contains(i.suggestion, "divide")
    @test contains(only_issue(; costate_normalisation="n").msg, "is not 0 or -1")
    # a function that throws its own DomainError is not a question of domain
    i = only_issue(; state=t -> [sqrt(t - 0.5), 0.0])
    @test contains(i.msg, "cannot be evaluated at t0") && contains(i.msg, "sqrt")
end

@testset "the rows of a producer's trajectory of one row" begin
    # a block of two labels, whose multipliers are a trajectory type of the producer
    one_row = OCM.FunctionTrajectory(t -> [t], (1,))
    @test OCM.SelectedTrajectory(one_row, [1])([0.0, 1.0]) == [0.0, 1.0]
    X = Affine([0.0, 0.0], [1.0, -1.0], (0.0, 1.0))
    @test OCM.Solutions._select(X, [2])(0.5) == -0.5 && OCM.Solutions._select(X, 1:2) === X
end

@testset "the checker: a grid outside the times, a tolerance that is not one" begin
    s = TK.exact_solution(:double_integrator_energy)
    for (f, ctx) in (
        (g -> TK.check_solution(s; grid=g), "check_solution"),
        (g -> computed_violation(s; grid=g), "computed_violation"),
        (
            g -> computed_violation(s, first(constraint_labels(model(s))); grid=g),
            "computed_violation",
        ),
    )
        error_of(g) =
            try
                f(g)
            catch e
                e
            end
        e = error_of([0.0, 1.2, 0.5, 1.5])
        @test e isa IncorrectArgument && e.got == "1.2, 1.5" && e.context == ctx
        @test e.msg == "2 points of the grid are outside [t0, tf] = [0.0, 1.0]"
        @test contains(e.suggestion, "range(0.0, 1.0; length=101)")
        @test startswith(error_of([-0.1]).msg, "1 point of the grid is outside")
        @test error_of(2:0.5:9).got == "2.0, 2.5, 3.0, 3.5, 4.0, …"
        @test error_of([NaN]) isa IncorrectArgument
        # outside by rounding: accepted, as by the trajectories
        @test !(error_of([0.0, 0.5, nextfloat(1.0)]) isa Exception)
    end
    for tol in (NaN, 0, -1e-6, "1e-6")
        @test_throws IncorrectArgument TK.check_solution(s; grid=[0.5], tol)
    end
end

@testset "labels and kinds given as strings, and those that are not" begin
    s = TK.exact_solution(:linear_max)
    k = first(k for k in constraint_kinds(model(s)) if has_multipliers(s, k))
    l = first(
        l for l in constraint_labels(model(s)) if
        OCM.kind_symbol(OCM.declaration_kind(constraint(model(s), l))) === k
    )
    @test has_multipliers(s, string(k)) && !has_multipliers(s, "nonsense")
    @test multipliers(s, string(k)) === multipliers(s, k)
    # the string is converted: the same types as with a symbol
    @test typeof(multiplier(s, string(l))) === typeof(multiplier(s, l))
    g = range(0, 1; length=5)
    @test computed_violation(s, string(l); grid=g) == computed_violation(s, l; grid=g)
    @test_throws IncorrectArgument multipliers(s, "")
    error_of(x) =
        try
            multipliers(s, x)
        catch e
            e
        end
    e = error_of(:nonsense)
    @test e isa IncorrectArgument &&
        contains(e.msg, "the model has no constraint of kind :nonsense")
    e = error_of(l)
    @test e isa IncorrectArgument && contains(e.msg, ":$l is the label of a constraint")
    @test contains(e.suggestion, "multiplier(sol, :$l)")
    # a kind of the package that the model does not have
    @test !has_constraints(model(s), :path) && error_of(:path) isa PreconditionError
end

@testset "components of a sampled trajectory in a solution" begin
    s = TK.exact_solution(:double_integrator_energy)
    g = collect(range(0, 1; length=1001))
    S = OCM.SelectedTrajectory
    part(X) = S(SampledTrajectory(g, vcat(X(g), X(g)[1:1, :])), [1, 2])
    sampled = changed(s; state=(g, state(s)(g)), costate=(g, costate(s)(g)))
    selected = changed(s; state=part(state(s)), costate=part(costate(s)))
    @test time_grid(selected) == time_grid(sampled) == g
    # the checker knows that the values are sampled, as for the whole trajectory
    for tol in (1e-3, 1e-5)
        @test fails(selected; tol) == fails(sampled; tol)
    end
    @test contains(
        sprint(show, MIME("text/plain"), selected), "sampled on 1001 points, linear"
    )
end

@testset "the checker: sampled solutions, at the ends of the grid" begin
    s = TK.exact_solution(:double_integrator_energy)
    g = range(0, 1; length=101)
    sampled = changed(s; state=(g, state(s)(g)), costate=(g, costate(s)(g)))
    @test isempty(fails(sampled; tol=1e-3))
    @test has(fails(sampled; tol=1e-5), "the dynamics")     # the interpolation
    # functions are checked at the ends, and only the ends is not enough for samples
    @test has(
        fails(changed(s; control=t -> t == 1 ? 0.0 : control(s)(t)); grid=g), "t = 1.0"
    )
    rs = fails(sampled; grid=[0.0, 1.0])
    @test has(rs, "the dynamics is not checked") && has(rs, "the costate equation is not")
    # no variable in the problem: not named
    rs = fails(changed(s; multipliers=(;)); grid=g)
    @test length(rs) == 1 && !has(rs, "variable")
end

@testset "the checker: at the edge of the domain of a function" begin
    ocp = @def begin
        t ∈ [0, 1], time
        x ∈ R, state
        u ∈ R, control
        x(0) == 0
        ẋ(t) == 2sqrt(x(t)) + u(t)
        ∫(0.5u(t)^2) → min
    end
    root(x) = Solution(
        ocp;
        state=x,
        control=t -> 0.0,
        costate=t -> 0.0,
        objective=0.0,
        successful=true,
        multipliers=(boundary=0,),
    )
    s = root(t -> t^2)
    @test isempty(fails(s; grid=range(0, 1; length=11)))
    @test isempty(fails(s; grid=[0, 1e-3, 1e-2, 1]))        # steps smaller than x
    @test has(fails(s; grid=[0.0]), "the costate equation is not checked")
    @test has(fails(root(t -> 0.0); grid=[0.5]), "equation is not checked at t = 0.5")
end

@testset "the checker: a small free final time" begin
    for T in (1.0, 1e-2, 1e-6, 1e-9)
        k = T^2
        ocp = @def begin
            tf ∈ R, variable
            t ∈ [0, tf], time
            x ∈ R, state
            u ∈ R, control
            x(0) == 0
            ẋ(t) == u(t)
            tf + $k / tf + ∫(0.5u(t)^2) → min
        end
        stopped(tf) = Solution(
            ocp;
            state=t -> 0.0,
            control=t -> 0.0,
            variable=tf,
            costate=t -> 0.0,
            objective=tf + k / tf,
            successful=true,
            multipliers=(boundary=0,),
        )
        @test isempty(fails(stopped(T); grid=range(0, T; length=5)))
        @test has(
            fails(stopped(2T); grid=range(0, 2T; length=5)), "condition on the variable"
        )
    end
    # a cost that is not defined at negative times: no exception
    ocp = @def begin
        tf ∈ R, variable
        t ∈ [0, tf], time
        x ∈ R, state
        u ∈ R, control
        x(0) == 0
        ẋ(t) == u(t)
        sqrt(tf) + ∫(0.5u(t)^2) → min
    end
    s = Solution(
        ocp;
        state=t -> 0.0,
        control=t -> 0.0,
        variable=1e-6,
        costate=t -> 0.0,
        objective=1e-3,
        successful=true,
        multipliers=(boundary=0,),
    )
    @test has(fails(s; grid=range(0, 1e-6; length=5)), "condition on the variable fails")
end

@testset "the type of a solution is known to the compiler" begin
    ocp = build(OCM.TestKit.problem(:double_integrator_energy).pre)
    g = [0.0, 0.5, 1.0]
    make(ocp, g, X, U) = Solution(
        ocp;
        state=(g, X),
        control=(g, U),
        costate=(g, X),
        objective=1.0,
        successful=true,
    )
    @test (@inferred make(ocp, g, zeros(2, 3), zeros(3))) isa Solution
    with_functions(ocp) =
        Solution(ocp; state=t -> [t, 1.0], control=t -> 0.0, objective=1.0, successful=true)
    @test (@inferred with_functions(ocp)) isa Solution
    # the multipliers too
    pre = PreModel(ocp)
    constraint!(pre, :path; f=(r, t, x, u, v) -> (r[1]=x[1]; nothing), lb=0, label=:p)
    ocp = build(pre)
    with_multipliers(ocp, g, X, U) = Solution(
        ocp;
        state=(g, X),
        control=(g, U),
        multipliers=(path=(g, U),),
        objective=1.0,
        successful=true,
    )
    sol = @inferred with_multipliers(ocp, g, zeros(2, 3), [0.0, 1.0, 0.0])
    @test multipliers(sol, :path)(0.5) == 1.0
end

@testset "what the constructor of Solution assumes" begin
    S = OptimalControlModels.Solutions
    # a missing value is reported before it is read
    @test S._present(1) == 1
    @test_throws InconsistentSolution S._present(nothing)
    @test_throws InconsistentSolution S._by_kind((; path=1), nothing)
    @test S._given_text(3) == "Int64" && S._given_text((; path=1)) == "(:path,)"
end

# a nonlinear kind with a block, and a function of a declaration, of its own
struct ScaledKind <: OCM.Constraints.AbstractNonlinearKind end
OCM.Constraints.constraint_kind(::Val{:scaled}) = ScaledKind()
OCM.Constraints.kind_symbol(::ScaledKind) = :scaled
OCM.Constraints.signature(::ScaledKind) = OCM.Constraints.PathShape()
function OCM.Models.constraint_function(
    ::ScaledKind, d::OCM.AbstractConstraintDeclaration, ocp::OCM.AbstractModel
)
    return (t, x, u, v) -> 10 * x[1]
end
function OCM.Constraints.assemble(
    k::ScaledKind, decls::AbstractVector{<:Pair}, pre::PreModel
)
    b = invoke(
        OCM.Constraints.assemble,
        Tuple{OCM.Constraints.AbstractNonlinearKind,AbstractVector{<:Pair},PreModel},
        k,
        decls,
        pre,
    )
    f! = (c, t, x, u, v) -> (c[1]=10 * x[1]; nothing)         # not a `Stacked`
    return OCM.Constraints.NonlinearBlock(k, f!, b.lb, b.ub, b.labels, b.rows)
end

@testset "the violation of a kind with a block of its own" begin
    pre = PreModel()
    time!(pre; t0=0, tf=1)
    state!(pre, 1)
    dynamics!(pre, (dx, t, x, u, v) -> (dx[1]=x; nothing))
    objective!(pre, :min; mayer=(x0, xf, v) -> xf)
    constraint!(pre, :scaled; f=(c, t, x, u, v) -> (c[1]=x; nothing), ub=0, label=:ten)
    time_dependence!(pre; autonomous=true)
    s = Solution(build(pre); state=t -> 1.0 + t, objective=2.0, successful=true)
    @test computed_violation(s, :ten; grid=[0.0, 1.0]) == 20.0
    @test computed_violation(s; grid=[0.0, 1.0]) == 20.0
end
