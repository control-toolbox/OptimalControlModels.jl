using OptimalControlModels.PreModels: PreModel, is_declared, declared_names,
    EmptyDefinition, ExpressionDefinition, AbstractDefinition
using OptimalControlModels.Dynamics: FullDynamics, PartialDynamics, Stacked,
    dynamics_parts, assemble_dynamics, dynamics_issues
using OptimalControlModels.Objective: MayerTerm, LagrangeTerm, find_term, has_term
using OptimalControlModels.Times: FixedTime, FreeTime

f!(dx, t, x, u, v) = (dx .= 0; nothing)
g(x0, xf, v) = 0.0
f0(t, x, u, v) = 0.0

@testset "fresh pre-model" begin
    pre = PreModel()
    for w in (:time, :state, :control, :variable, :dynamics, :objective, :time_dependence, :definition)
        @test !is_declared(pre, w)
    end
    @test isempty(declared_names(pre))
end

@testset "state, control, variable" begin
    pre = PreModel()
    state!(pre, 2)
    @test pre.state.name == "x" && pre.state.components == ["x₁", "x₂"]
    @test_throws PreconditionError state!(pre, 3)
    state!(pre, 2, :y, [:a, :b]; replace=true)
    @test pre.state.name == "y" && pre.state.components == ["a", "b"]
    control!(pre, 1)
    @test pre.control.components == ["u"]
    @test_throws PreconditionError control!(pre, 1)
    variable!(pre, 1, "tf")
    @test pre.variable.components == ["tf"]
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
    @test pre2.state.components == ["x"]
    # replacing keeps own names available
    state!(pre, 2, :y, [:a, :c]; replace=true)
    @test pre.state.components == ["a", "c"]
end

@testset "time!" begin
    pre = PreModel()
    time!(pre; t0=0, tf=1)
    @test pre.times.initial == FixedTime("t0", 0.0)
    @test pre.times.final == FixedTime("tf", 1.0)
    @test pre.time.name == "t"
    @test_throws PreconditionError time!(pre; t0=0, tf=2)
    time!(pre; t0=0, tf=2, time_name=:s, replace=true)
    @test pre.times.final.value == 2.0 && pre.time.name == "s"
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
    @test pre.times.initial == FreeTime("t0", 1) && pre.times.final == FreeTime("tf", 2)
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
    @test pre.times.final == FreeTime("tf", 1)
end

@testset "dynamics!" begin
    pre = PreModel()
    dynamics!(pre, f!)
    @test pre.dynamics == FullDynamics(f!)
    @test_throws PreconditionError dynamics!(pre, f!)
    h!(dx, t, x, u, v) = nothing
    dynamics!(pre, h!; replace=true)
    @test pre.dynamics.f! === h!
    # partial requires state
    @test_throws PreconditionError dynamics!(PreModel(), 1, f!)
    state!(pre, 3)
    @test_throws PreconditionError dynamics!(pre, 1, f!)       # full is set
    dynamics!(pre, 1:2, f!; replace=true)                      # discards full
    @test pre.dynamics isa PartialDynamics
    @test_throws IncorrectArgument dynamics!(pre, 2, f!)       # overlap
    @test_throws PreconditionError dynamics!(pre, 1:2, f!)     # same range
    dynamics!(pre, 1:2, h!; replace=true)
    @test pre.dynamics.parts[1] == ((1:2) => h!)
    @test_throws IncorrectArgument dynamics!(pre, 4, f!)       # outside
    @test_throws IncorrectArgument dynamics!(pre, 3:2, f!)     # empty
    @test_throws MethodError dynamics!(pre, 1:2:3, f!)         # not a unit range
    dynamics!(pre, 3, f!)
    @test dynamics_parts(pre.dynamics, 3) == [(1:2) => h!, (3:3) => f!]
    @test isempty(dynamics_issues(pre.dynamics, 3))
    @test length(dynamics_issues(pre.dynamics, 4)) == 1        # row 4 missing
    # full on partial with replace
    dynamics!(pre, f!; replace=true)
    @test pre.dynamics isa FullDynamics
end

@testset "partial dynamics: assembly and issues" begin
    a!(dx, t, x, u, v) = (dx[1] = x[2]; nothing)
    b!(dx, t, x, u, v) = (dx[1] = u; dx[2] = -x[1]; nothing)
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
    @test occursin("[3]", dynamics_issues(d2, 3)[1].reason)
    @test assemble_dynamics(FullDynamics(a!), 3) === a!
    @test dynamics_parts(FullDynamics(a!), 3) == [(1:3) => a!]
end

@testset "objective!" begin
    pre = PreModel()
    objective!(pre; mayer=g)
    @test pre.objective.criterion == :min
    @test has_term(pre.objective, MayerTerm) && !has_term(pre.objective, LagrangeTerm)
    @test find_term(pre.objective, MayerTerm).g === g
    @test_throws PreconditionError objective!(pre; lagrange=f0)
    objective!(pre, :max; mayer=g, lagrange=f0, replace=true)
    @test pre.objective.criterion == :max
    @test find_term(pre.objective, LagrangeTerm).f0 === f0
    @test @inferred(find_term(pre.objective, LagrangeTerm)) isa LagrangeTerm
    @test_throws IncorrectArgument objective!(PreModel(), :minimize; mayer=g)
    @test_throws IncorrectArgument objective!(PreModel())
end

@testset "time_dependence! and definition!" begin
    pre = PreModel()
    @test_throws UndefKeywordError time_dependence!(pre)
    time_dependence!(pre; autonomous=true)
    @test pre.time_dependence === Autonomous()
    @test_throws PreconditionError time_dependence!(pre; autonomous=false)
    time_dependence!(pre; autonomous=false, replace=true)
    @test pre.time_dependence === NonAutonomous()
    @test pre.definition isa EmptyDefinition
    definition!(pre, :(x = 1))
    @test pre.definition == ExpressionDefinition(:(x = 1))
    @test_throws PreconditionError definition!(pre, :(x = 2))
    definition!(pre, :(x = 2); replace=true)
    @test pre.definition.expr == :(x = 2)
end

@testset "order is free except where a dimension is needed" begin
    pre = PreModel()
    objective!(pre; lagrange=f0)
    dynamics!(pre, f!)
    time_dependence!(pre; autonomous=true)
    time!(pre; t0=0, tf=1)
    state!(pre, 2)
    control!(pre, 1)
    @test all(is_declared(pre, w) for w in (:time, :state, :control, :dynamics, :objective, :time_dependence))
    @test !is_declared(pre, :variable)
end

@testset "hash consistent with ==" begin
    @test hash(FullDynamics(f!)) == hash(FullDynamics(f!))
    @test hash(PartialDynamics([(1:2) => f!])) == hash(PartialDynamics([(1:2) => f!]))
    @test length(Set([MayerTerm(g), MayerTerm(g)])) == 1
    @test hash(ExpressionDefinition(:(x = 1))) == hash(ExpressionDefinition(:(x = 1)))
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
    @test length(dynamics_issues(pre.dynamics, 2)) == 1
    @test_throws IncorrectArgument dynamics!(pre, 3, a!; replace=true)   # outside 1:2
    dynamics!(pre, 2, a!; replace=true)    # drops 3:3 (outside) and 1:2 (overlap)
    @test pre.dynamics.parts == [(2:2) => a!]
    dynamics!(pre, 1, a!)
    @test isempty(dynamics_issues(pre.dynamics, 2))
    @test occursin("empty range", dynamics_issues(PartialDynamics([(1:2) => a!, (2:1) => a!]), 2)[1].reason)
end
