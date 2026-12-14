using OptimalControlModels.PreModels:
    PreModel, is_declared, declared_names, EmptyDefinition, AbstractDefinition, definition!
using OptimalControlModels.Dynamics:
    FullDynamics,
    PartialDynamics,
    Stacked,
    dynamics_parts,
    assemble_dynamics,
    dynamics_issues
using OptimalControlModels.Objective: MayerTerm, LagrangeTerm, find_term, has_term
using OptimalControlModels.Times: FixedTime, FreeTime

f!(dx, t, x, u, v) = (dx.=0; nothing)
g(x0, xf, v) = 0.0
f0(t, x, u, v) = 0.0

@testset "fresh pre-model" begin
    pre = PreModel()
    for w in (
        :time,
        :state,
        :control,
        :variable,
        :dynamics,
        :objective,
        :time_dependence,
        :definition,
    )
        @test !is_declared(pre, w)
    end
    @test isempty(declared_names(pre))
end

@testset "state, control, variable" begin
    pre = PreModel()
    state!(pre, 2)
    @test name(state(pre)) == "x" && components(state(pre)) == ("x₁", "x₂")
    @test_throws PreconditionError state!(pre, 3)
    state!(pre, 2, :y, [:a, :b]; replace=true)
    @test name(state(pre)) == "y" && components(state(pre)) == ("a", "b")
    control!(pre, 1)
    @test components(control(pre)) == ("u",)
    @test_throws PreconditionError control!(pre, 1)
    variable!(pre, 1, "tf")
    @test components(variable(pre)) == ("tf",)
    # dimensions
    @test_throws IncorrectArgument state!(PreModel(), 0)
    @test_throws IncorrectArgument control!(PreModel(), -1)
    @test_throws IncorrectArgument state!(PreModel(), 2, "x", ["a"])
    # names
    @test_throws IncorrectArgument control!(pre, 1, "a"; replace=true)   # state component
    @test_throws IncorrectArgument variable!(pre, 1, "y"; replace=true)  # state name
    @test_throws IncorrectArgument state!(PreModel(), 2, "x", ["a", "a"])
    @test_throws IncorrectArgument state!(PreModel(), 2, "x", ["x", "b"])
    # a dimension-1 argument may name its component after itself
    pre2 = PreModel()
    state!(pre2, 1, "x", ["x"])
    @test components(state(pre2)) == ("x",)
    # replacing keeps own names available
    state!(pre, 2, :y, [:a, :c]; replace=true)
    @test components(state(pre)) == ("a", "c")
end

@testset "time!" begin
    pre = PreModel()
    time!(pre; t0=0, tf=1)
    @test OCM.initial_point(times(pre)) == FixedTime("t0", 0.0)
    @test OCM.final_point(times(pre)) == FixedTime("tf", 1.0)
    @test time_name(pre) == "t"
    @test_throws PreconditionError time!(pre; t0=0, tf=2)
    time!(pre; t0=0, tf=2, time_name=:s, replace=true)
    @test OCM.final_point(times(pre)).value == 2.0 && time_name(pre) == "s"
    # exactly one of t0/ind0
    @test_throws IncorrectArgument time!(PreModel(); tf=1)
    @test_throws IncorrectArgument time!(PreModel(); t0=0, ind0=1, tf=1)
    # free time needs the variable, and a valid index
    @test_throws PreconditionError time!(PreModel(); t0=0, indf=1)
    pre = PreModel()
    variable!(pre, 2)
    @test_throws IncorrectArgument time!(pre; t0=0, indf=3)
    @test_throws IncorrectArgument time!(pre; ind0=1, indf=1)
    time!(pre; ind0=1, indf=2)
    @test OCM.initial_point(times(pre)) == FreeTime("t0", 1) &&
        OCM.final_point(times(pre)) == FreeTime("tf", 2)
    # order of fixed times
    @test_throws IncorrectArgument time!(PreModel(); t0=1, tf=1)
    @test_throws IncorrectArgument time!(PreModel(); t0=0, tf=Inf)
    # time name clashes
    pre = PreModel()
    state!(pre, 1, "t")
    @test_throws IncorrectArgument time!(pre; t0=0, tf=1)
    # a variable may be named tf
    pre = PreModel()
    variable!(pre, 1, "tf")
    time!(pre; t0=0, indf=1)
    @test OCM.final_point(times(pre)) == FreeTime("tf", 1)
end

@testset "dynamics!" begin
    pre = PreModel()
    dynamics!(pre, f!)
    @test dynamics_declaration(pre) == FullDynamics(f!)
    @test_throws PreconditionError dynamics!(pre, f!)
    h!(dx, t, x, u, v) = nothing
    dynamics!(pre, h!; replace=true)
    @test dynamics_declaration(pre).f! === h!
    # partial requires state
    @test_throws PreconditionError dynamics!(PreModel(), 1, f!)
    state!(pre, 3)
    @test_throws PreconditionError dynamics!(pre, 1, f!)       # full is set
    dynamics!(pre, 1:2, f!; replace=true)                      # discards full
    @test dynamics_declaration(pre) isa PartialDynamics
    @test_throws IncorrectArgument dynamics!(pre, 2, f!)       # overlap
    @test_throws PreconditionError dynamics!(pre, 1:2, f!)     # same range
    dynamics!(pre, 1:2, h!; replace=true)
    @test dynamics_declaration(pre).parts[1] == ((1:2) => h!)
    @test_throws IncorrectArgument dynamics!(pre, 4, f!)       # outside
    @test_throws IncorrectArgument dynamics!(pre, 3:2, f!)     # empty
    @test_throws IncorrectArgument dynamics!(pre, 1:2:3, f!)   # overlaps 1:2
    dynamics!(pre, 3, f!)
    @test dynamics_parts(dynamics_declaration(pre), 3) == [(1:2) => h!, (3:3) => f!]
    @test isempty(dynamics_issues(dynamics_declaration(pre), 3))
    @test length(dynamics_issues(dynamics_declaration(pre), 4)) == 1        # row 4 missing
    # full on partial with replace
    dynamics!(pre, f!; replace=true)
    @test dynamics_declaration(pre) isa FullDynamics
end

@testset "partial dynamics: assembly and issues" begin
    a!(dx, t, x, u, v) = (dx[1]=x[2]; nothing)
    b!(dx, t, x, u, v) = (dx[1]=u; dx[2]=-x[1]; nothing)
    d = PartialDynamics([(2:3) => b!, (1:1) => a!])
    F = assemble_dynamics(d, 3)
    @test F isa Stacked
    dx = zeros(3)
    F(dx, 0.0, [1.0, 2.0, 3.0], 5.0, nothing)
    @test dx == [2.0, 5.0, -1.0]
    x = [1.0, 2.0, 3.0]
    @test allocs(F, dx, 0.0, x, 5.0, nothing) == 0
    @test length(dynamics_issues(d, 2)) ≥ 1    # piece outside 1:2
    d2 = PartialDynamics([(1:2) => a!])
    @test occursin("[3]", dynamics_issues(d2, 3)[1].msg)
    @test assemble_dynamics(FullDynamics(a!), 3) === a!
    @test dynamics_parts(FullDynamics(a!), 3) == [(1:3) => a!]
end

@testset "objective!" begin
    pre = PreModel()
    objective!(pre; mayer=g)
    @test objective(pre).criterion == :min
    @test has_term(objective(pre), MayerTerm) && !has_term(objective(pre), LagrangeTerm)
    @test find_term(objective(pre), MayerTerm).g === g
    @test_throws PreconditionError objective!(pre; lagrange=f0)
    objective!(pre, :max; mayer=g, lagrange=f0, replace=true)
    @test objective(pre).criterion == :max
    @test find_term(objective(pre), LagrangeTerm).f0 === f0
    @test @inferred(find_term(objective(pre), LagrangeTerm)) isa LagrangeTerm
    @test_throws IncorrectArgument objective!(PreModel(), :minimize; mayer=g)
    @test_throws IncorrectArgument objective!(PreModel())
end

@testset "time_dependence! and definition!" begin
    pre = PreModel()
    @test_throws UndefKeywordError time_dependence!(pre)
    time_dependence!(pre; autonomous=true)
    @test time_dependence(pre) === Autonomous
    @test_throws PreconditionError time_dependence!(pre; autonomous=false)
    time_dependence!(pre; autonomous=false, replace=true)
    @test time_dependence(pre) === NonAutonomous
    @test definition(pre) isa EmptyDefinition
    @test isnothing(definition!(pre, BlockDefinition(:(x = 1))))
    @test definition(pre) == BlockDefinition(:(x = 1)) && is_declared(pre, :definition)
    @test_throws PreconditionError definition!(pre, BlockDefinition(:(x = 2)))
    definition!(pre, BlockDefinition(:(x = 2)); replace=true)
    @test definition(pre).expr == :(x = 2)
    # an expression is not a definition; the setter is public, and not exported
    @test_throws MethodError definition!(PreModel(), :(x = 1))
    @test !Base.isexported(OCM, :definition!)
    VERSION < v"1.11" || @test Base.ispublic(OCM, :definition!)
end

@testset "order is free except where a dimension is needed" begin
    pre = PreModel()
    objective!(pre; lagrange=f0)
    dynamics!(pre, f!)
    time_dependence!(pre; autonomous=true)
    time!(pre; t0=0, tf=1)
    state!(pre, 2)
    control!(pre, 1)
    @test all(
        is_declared(pre, w) for
        w in (:time, :state, :control, :dynamics, :objective, :time_dependence)
    )
    @test !is_declared(pre, :variable)
end

@testset "hash consistent with ==" begin
    @test hash(FullDynamics(f!)) == hash(FullDynamics(f!))
    @test hash(PartialDynamics([(1:2) => f!])) == hash(PartialDynamics([(1:2) => f!]))
    @test length(Set([MayerTerm(g), MayerTerm(g)])) == 1
    pre1, pre2 = PreModel(), PreModel()
    objective!(pre1; mayer=g, lagrange=f0)
    objective!(pre2; mayer=g, lagrange=f0)
    @test pre1.objective == pre2.objective && hash(pre1.objective) == hash(pre2.objective)
end

@testset "partial dynamics repaired after a change of dimension" begin
    a!(dx, t, x, u, v) = nothing
    pre = PreModel()
    state!(pre, 3)
    dynamics!(pre, 1:2, a!)
    dynamics!(pre, 3, a!)
    state!(pre, 2; replace=true)
    @test length(dynamics_issues(dynamics_declaration(pre), 2)) == 1
    @test_throws IncorrectArgument dynamics!(pre, 3, a!; replace=true)   # outside 1:2
    dynamics!(pre, 2, a!; replace=true)    # drops 3:3 (outside) and 1:2 (overlap)
    @test dynamics_declaration(pre).parts == [(2:2) => a!]
    dynamics!(pre, 1, a!)
    @test isempty(dynamics_issues(dynamics_declaration(pre), 2))
    @test occursin(
        "empty range",
        dynamics_issues(PartialDynamics([(1:2) => a!, (2:1) => a!]), 2)[1].msg,
    )
end

@testset "dynamics on any set of rows" begin
    odd!(dx, t, x, u, v) = (dx[1]=x[2]; dx[2]=u; nothing)
    even!(dx, t, x, u, v) = (dx[1]=x[3]; nothing)
    function model(rg)
        pre = PreModel()
        time!(pre; t0=0, tf=1)
        state!(pre, 3)
        control!(pre, 1)
        dynamics!(pre, rg, odd!)
        dynamics!(pre, 2, even!)
        objective!(pre; mayer=(x0, xf, v) -> xf[1])
        time_dependence!(pre; autonomous=true)
        return build(pre)
    end
    for rg in (1:2:3, [1, 3], Int32[1, 3])
        ocp = model(rg)
        dx = zeros(3)
        dynamics(ocp)(dx, 0.0, [1.0, 2.0, 3.0], 4.0, nothing)
        @test dx == [2, 3, 4]
        @test first.(dynamics_parts(ocp)) == [[1, 3], 2:2]
        @test build(PreModel(ocp)) == ocp
        @test allocs(dynamics(ocp), dx, 0.0, [1.0, 2.0, 3.0], 4.0, nothing) == 0
        @test occursin("rows [1, 3], 2", sprint(show, MIME"text/plain"(), ocp))
    end
    # the order of the rows is that of the buffer
    dx = zeros(3)
    dynamics(model([3, 1]))(dx, 0.0, [1.0, 2.0, 3.0], 4.0, nothing)
    @test dx == [4, 3, 2]
    # no mutable state shared, with the caller or through the getters
    rg = [1, 3]
    ocp = model(rg)
    rg[1] = 2
    first(dynamics_parts(ocp)[1])[1] = 2
    @test first(dynamics_parts(ocp)[1]) == [1, 3]
    # consecutive rows are stored as a range
    pre = PreModel()
    state!(pre, 3)
    dynamics!(pre, [2, 3], odd!)
    @test first(dynamics_declaration(pre).parts[1]) isa UnitRange
    @test_throws IncorrectArgument dynamics!(pre, [1, 3], odd!)        # overlap
    @test_throws IncorrectArgument dynamics!(pre, [1, 1], odd!)        # repeated
    @test_throws IncorrectArgument dynamics!(pre, [1, 4], odd!)        # outside
    @test_throws IncorrectArgument dynamics!(pre, Int[], odd!)
    dynamics!(pre, [3, 1], odd!; replace=true)                         # drops 2:3
    @test first.(dynamics_declaration(pre).parts) == [[3, 1]]
    @test validate(pre)[end] isa Issue
    # the same rows in another order are the same piece
    @test_throws PreconditionError dynamics!(pre, [1, 3], even!)
    dynamics!(pre, [1, 3], even!; replace=true)
    @test only(dynamics_declaration(pre).parts) == ([1, 3] => even!)
    # pieces given as an object: any rows, empty pieces reported and repaired
    d = PartialDynamics([Base.OneTo(1) => odd!, Int32(2):Int32(2) => odd!, 3:-1:3 => odd!])
    @test first.(d.parts) == [1:1, 2:2, 3:3]
    pre = PreModel()
    state!(pre, 2)
    dynamics!(pre, PartialDynamics([1:2 => odd!, Int[] => odd!]))
    @test occursin("rows", sprint(show, MIME"text/plain"(), pre))
    dynamics!(pre, 1:2, even!; replace=true)
    @test only(dynamics_declaration(pre).parts) == (1:2 => even!)
    # the assembled function does not share the rows of the declaration
    ocp = model([1, 3])
    first(dynamics_declaration(ocp).parts[1])[1] = 2
    dx = zeros(3)
    dynamics(ocp)(dx, 0.0, [1.0, 2.0, 3.0], 4.0, nothing)
    @test dx == [2, 3, 4]
end

@testset "the text of a second declaration" begin
    pre = PreModel()
    time_dependence!(pre; autonomous=true)
    e = try
        time_dependence!(pre; autonomous=false)
    catch err
        err
    end
    @test e isa PreconditionError && e.context == "time_dependence!"
    @test e.msg == "time_dependence is already declared"
    @test e.suggestion == "call time_dependence! with replace=true to replace it"
end
