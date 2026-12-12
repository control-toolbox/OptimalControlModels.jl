# The interior-point extension is defined outside the package (test/extensions/), through
# the developer API only.
include(joinpath(@__DIR__, "extensions", "InteriorPointConstraints.jl"))
using .InteriorPointConstraints: InteriorPoint, InteriorBlock
using OptimalControlModels.Constraints: known_kinds

struct MuArgument <: OptimalControlModels.AbstractArgument
    name::String
    components::Vector{String}
end
Base.:(==)(a::MuArgument, b::MuArgument) = a.name == b.name && a.components == b.components
Base.hash(a::MuArgument, h::UInt) = hash(a.components, hash(a.name, h))
struct NoKindBlock <: OptimalControlModels.AbstractConstraintBlock end
# an argument whose dimension cannot be read once BAD_SAMPLE is set
const BAD_SAMPLE = Ref(false)
struct BadSampleArgument <: OptimalControlModels.AbstractArgument
    name::String
    components::Vector{String}
end
function OptimalControlModels.dimension(a::BadSampleArgument)
    return BAD_SAMPLE[] ? error("no dimension") : length(a.components)
end
struct NoHookTerm <: OptimalControlModels.AbstractObjectiveTerm end
problem_pre(s) = OptimalControlModels.TestKit.problem(s).pre

function interior_pre()
    pre = PreModel()
    variable!(pre, 2, "w", ["tf", "τ"])
    time!(pre; t0=0, indf=1)
    time_point!(pre, :t1; t=0.5)
    time_point!(pre, "τ"; ind=2)
    state!(pre, 2)
    control!(pre, 1)
    dynamics!(pre, (dx, t, x, u, v) -> (dx[1]=x[2]; dx[2]=u; nothing))
    objective!(pre, :min; mayer=(x0, xf, v) -> v[1])
    constraint!(
        pre,
        :interior;
        time=:t1,
        f=(val, xτ, v) -> (val[1]=xτ[1]; nothing),
        lb=0,
        ub=0,
        label=:pass,
    )
    constraint!(
        pre,
        :interior;
        time="τ",
        f=(val, xτ, v) -> (val.=xτ; nothing),
        lb=[1, -1],
        ub=[1, 1],
    )
    time_dependence!(pre; autonomous=true)
    return pre
end

@testset "check_supported: a consumer of the reference API (finding 25)" begin
    ocp = build(interior_pre())
    @test dim_constraints(ocp, :interior) == 3 && dim_boundary_constraints_nl(ocp) == 0
    issues = unsupported_members(ocp)
    @test length(issues) == 1 && occursin("kind :interior", issues[1].reason)
    err = try
        check_supported(ocp)
        nothing
    catch e
        e
    end
    @test err isa IncorrectArgument && occursin(":interior", err.reason)
    @test check_supported(ocp; kinds=(:interior, :path)) === nothing
    @test isempty(unsupported_members(build(problem_pre(:goddard))))
    # a consumer that handles fewer members than the reference API
    ocp2 = build(problem_pre(:double_integrator_time))
    @test length(unsupported_members(ocp2; terms=(OptimalControlModels.LagrangeTerm,))) == 1
    @test length(
        unsupported_members(
            build(problem_pre(:partial_dynamics));
            dynamics=(OptimalControlModels.FullDynamics,),
        ),
    ) == 1
end

@testset "check_conventions: extension kinds and arguments (finding 24)" begin
    TK = OptimalControlModels.TestKit
    ocp = build(interior_pre())
    # without the hooks of the extension: reported as not checked, not silently passed
    # (this testset must run before InteriorPointTestKit is loaded)
    @assert !isdefined(@__MODULE__, :InteriorPointTestKit)
    issues = TK.check_conventions(ocp)
    @test length(issues) == 1
    @test occursin("constraints of kind :interior not checked", issues[1].reason)
    @test occursin("block_callbacks", issues[1].reason)
    @test TK.block_callbacks(constraint_block(ocp, :interior)) === nothing
    @test TK.sample_arguments(InteriorPointConstraints.InteriorShape(), ocp) === nothing
    # with them: every label is called
    Base.include(@__MODULE__, joinpath(@__DIR__, "extensions", "InteriorPointTestKit.jl"))
    @test isempty(Base.invokelatest(TK.check_conventions, ocp))
    pre = interior_pre()
    constraint!(
        pre,
        :interior;
        time=:t1,
        f=(val, xτ, v) -> (val[1]=xτ[3]; nothing),
        lb=0,
        label=:bad,
    )
    issues = Base.invokelatest(TK.check_conventions, build(pre))
    @test length(issues) == 1 &&
        occursin("interior constraint :bad threw", issues[1].reason)
    # extension arguments reach the callbacks of the new shape
    pre = PreModel()
    time!(pre; t0=0, tf=1)
    time_point!(pre, :t1; t=0.5)
    state!(pre, 1)
    argument!(pre, :mu, MuArgument("μ", ["μ"]))
    dynamics!(pre, (dx, t, x, u, v, μ) -> (dx[1]=μ * x; nothing))
    objective!(pre, :min; mayer=(x0, xf, v, μ) -> xf)
    constraint!(
        pre, :interior; time=:t1, f=(val, xτ, v, μ) -> (val[1]=xτ - μ; nothing), lb=0
    )
    time_dependence!(pre; autonomous=true)
    @test isempty(Base.invokelatest(TK.check_conventions, build(pre)))
    # a hook that throws is reported, the names of blocks without the default layout
    issues = OptimalControlModels.Issue[]
    @test TK._hook(issues, "h", () -> error("boom")) isa TK._Failed
    @test occursin("h threw", only(issues).reason)
    @test TK._block_name(NoKindBlock()) == "constraint block NoKindBlock"
    @test TK._block_name(constraint_block(ocp, :interior)) ==
        "constraints of kind :interior"
    # a cost term without its hook: reported as not checked
    pre = interior_pre()
    pre.objective = OptimalControlModels.ObjectiveFunction(:min, (NoHookTerm(),))
    issues = Base.invokelatest(TK.check_conventions, build(pre))
    @test length(issues) == 1
    @test occursin("cost term 1 (NoHookTerm) not checked", issues[1].reason)
    # an argument whose sample cannot be made: reported, and no callback is called
    pre = PreModel()
    time!(pre; t0=0, tf=1)
    state!(pre, 1)
    argument!(pre, :bad, BadSampleArgument("μ", ["μ"]))
    dynamics!(pre, (dx, t, x, u, v, μ) -> error("not called"))
    objective!(pre, :min; mayer=(x0, xf, v, μ) -> xf)
    time_dependence!(pre; autonomous=true)
    ocp_bad = build(pre)
    BAD_SAMPLE[] = true
    issues = TK.check_conventions(ocp_bad)
    BAD_SAMPLE[] = false
    @test occursin("sample arguments threw", only(issues).reason)
    # the built-in hooks
    @test TK.block_callbacks(state_constraints_box(ocp)) == []
    @test isempty(TK.block_callbacks(path_constraints_nl(ocp)))
end

@testset "time points" begin
    pre = interior_pre()
    @test_throws PreconditionError time_point!(pre, :t1; t=0.2)
    time_point!(pre, :t1; t=0.25, replace=true)
    @test_throws IncorrectArgument time_point!(pre, :t0; t=0.1)
    @test_throws IncorrectArgument time_point!(pre, :s; t=0.1, ind=1)
    @test_throws IncorrectArgument time_point!(pre, :s; ind=3)
    @test_throws PreconditionError time_point!(PreModel(), :s; t=0)
    time!(pre; t0=0, indf=1, replace=true)        # interior points kept
    ocp = build(pre)
    @test [OptimalControlModels.name(p) for p in time_points(ocp)] == ["t0", "tf", "t1", "τ"]
    @test time_point(ocp, :t1) == OptimalControlModels.FixedTime("t1", 0.25)
    @test_throws PreconditionError time_point(ocp, :nope)
    # a free interior time whose index no longer fits
    variable!(pre, 1, "tf"; replace=true)
    @test any(occursin("τ has index 2", i.reason) for i in validate(pre))
end

@testset "interior-point constraints, as an extension" begin
    @test :interior in known_kinds()
    pre = interior_pre()
    ocp = build(pre)
    @test constraint_kinds(ocp) == (:interior,)
    blk = constraint_block(ocp, :interior)
    @test blk isa InteriorBlock
    @test dimension(blk) == 3
    @test blk.times == Dict(:pass => "t1", :interior_1 => "τ")
    val = zeros(2)
    blk.functions[:interior_1](val, [1.0, 0.5], [2.0, 1.0])
    @test val == [1.0, 0.5]
    # round trip, editing, display, issues: generic code handles the new kind
    @test build(PreModel(ocp)) == ocp
    @test OptimalControlModels.TestKit.check_round_trip(ocp)
    ocp2 = update_constraint(ocp, :pass; time="τ")
    @test constraint_block(ocp2, :interior).times[:pass] == "τ"
    @test_throws IncorrectArgument update_constraint(ocp, :pass; rg=1)
    # map_functions reaches the callbacks of the new kind
    ocp4 = OptimalControlModels.map_functions(f -> (a...) -> f(a...), ocp)
    val4 = zeros(2)
    constraint_block(ocp4, :interior).functions[:interior_1](val4, [1.0, 0.5], [2.0, 1.0])
    @test val4 == val
    @test constraint_block(ocp4, :interior).functions[:interior_1] !==
        constraint_block(ocp, :interior).functions[:interior_1]
    ocp3 = remove_constraint(ocp, :pass)
    @test dim_constraints(ocp3, :interior) == 2
    text = sprint(show, MIME"text/plain"(), ocp)
    @test occursin("interior (3 rows)", text)
    @test occursin(":pass  [0.0] ≤ h(x(t1), w) ≤ [0.0]", text)
    @test occursin("t1 = 0.5", text) && occursin("τ = τ (free)", text)
    @test occursin(":pass", sprint(show, MIME"text/plain"(), pre))
    # empty block when absent
    ocp0 = build(OptimalControlModels.TestKit.problem(:control_free).pre)
    @test dim_constraints(ocp0, :interior) == 0
    # a reference to an undeclared time point
    pre = interior_pre()
    constraint!(pre, :interior; time=:t2, f=(val, xτ, v) -> nothing, lb=0)
    @test any(occursin("\"t2\", not declared", i.reason) for i in validate(pre))
    @test_throws InconsistentModel build(pre)
    @test_throws IncorrectArgument constraint!(
        pre, :interior; f=(val, xτ, v) -> nothing, lb=0
    )
end

@testset "interior time points: checks" begin
    pre = PreModel()
    time!(pre; t0=0, tf=1)
    @test_throws IncorrectArgument time_point!(pre, :s; t=5.0)
    time_point!(pre, :s; t=0.5)
    @test_throws IncorrectArgument time!(pre; t0=0, tf=0.2, replace=true)   # checked at once
    pre = PreModel()
    variable!(pre, 2, "w")
    time!(pre; t0=0, indf=1)
    @test_throws IncorrectArgument time_point!(pre, :τ; ind=1)
    time_point!(pre, :τ; ind=2)
    variable!(pre, 1, "w"; replace=true)
    is = validate(pre)
    @test any(occursin("time_point!(pre, \"τ\"", i.suggestion) for i in is)
end

@testset "check_supported: keywords (review of PR #24)" begin
    ocp = build(interior_pre())
    R = OptimalControlModels.REFERENCE_KINDS
    @test check_supported(ocp; kinds=(R..., :interior)) === nothing
    @test check_supported(ocp; kinds=(String.(R)..., "interior")) === nothing
    @test check_supported(ocp; kinds=[R..., :interior]) === nothing
    @test length(unsupported_members(ocp; kinds=:interior)) == 0
    @test isempty(
        unsupported_members(ocp; kinds=:interior, terms=OptimalControlModels.MayerTerm)
    )
    @test_throws IncorrectArgument unsupported_members(ocp; kinds=1)
    @test_throws IncorrectArgument unsupported_members(ocp; terms=(:mayer,))
    @test_throws IncorrectArgument unsupported_members(ocp; kinds=(1, 2))
    @test_throws MethodError check_supported(ocp; kind=(:path,))
end

@testset "reading an extension constraint by its label" begin
    ocp = build(interior_pre())
    l = :pass
    kind, r = constraint_rows(ocp, l)
    @test kind === :interior
    b = constraint_block(ocp, :interior)
    @test r == rows(b, l)
    @test constraint_bounds(ocp, l) == (lower_bounds(b)[r], upper_bounds(b)[r])
    @test constraint_function(ocp, l)([3.0, 4.0], nothing) === 3.0   # (xτ, v)
    @test !has_default_label(ocp, l) && has_default_label(ocp, :interior_1)
end

@testset "the multipliers of an extension kind, with one method" begin
    ocp = build(interior_pre())
    r = dim_constraints(ocp, :interior)
    b = constraint_block(ocp, :interior)
    eq = lower_bounds(b) .== upper_bounds(b)
    λ = [e ? 1.0 : 0.0 for e in eq]
    sol = Solution(
        ocp;
        state=t -> [0.0, 0.0],
        control=t -> 0.0,
        variable=[2.0, 1.0],
        objective=2.0,
        successful=true,
        multipliers=(interior=(equality=λ,),),
    )
    @test multipliers(sol, :interior).equality == λ && length(λ) == r
end

@testset "the violation of an extension kind of unknown shape is not computed" begin
    ocp = build(interior_pre())
    sol = Solution(
        ocp;
        state=t -> [0.0, 0.0],
        control=t -> 0.0,
        variable=[2.0, 1.0],
        objective=2.0,
        successful=true,
    )
    l = first(l for l in constraint_labels(ocp) if constraint_rows(ocp, l)[1] === :interior)
    @test_throws PreconditionError constraints_violation(sol, l)
    # nothing but its shape is asked of such a kind
    @test OCM.Solutions._computed_violation(sol, l, nothing) === nothing
    # over all constraints: those that can be computed
    @test constraints_violation(sol; grid=[0.0, 1.0, 2.0]) isa Float64
end
