# What CTModels v0.21.4 accepts or returns, and OCM does not, or not in the same way. These
# tests describe the current behaviour of OCM: a change here is a change of contract.

@testset "accepted by CTModels, rejected by OCM" begin
    # a variable of dimension 0 (CTModels: the same as no variable)
    @test_throws IncorrectArgument variable!(PreModel(), 0)
    # bounds that bound nothing, or that no value satisfies
    @test_throws IncorrectArgument constraint!(
        ct_pre(), :state; lb=[-Inf, -Inf], ub=[Inf, Inf]
    )
    @test_throws IncorrectArgument constraint!(ct_pre(), :state; rg=1, lb=Inf)
    @test_throws IncorrectArgument constraint!(ct_pre(), :state; rg=1, ub=-Inf)
    # a constraint without rows
    f!(r, args...) = nothing
    @test_throws IncorrectArgument constraint!(ct_pre(), :state; rg=1:0, lb=Float64[])
    @test_throws IncorrectArgument constraint!(ct_pre(), :path; f=f!, lb=Float64[])
    # a keyword of another kind of constraint, even with the value `nothing`
    @test_throws IncorrectArgument constraint!(ct_pre(), :state; rg=1, f=nothing, lb=0)
    @test_throws IncorrectArgument constraint!(ct_pre(), :path; f=f!, rg=nothing, lb=0)
    # one component of the variable for both free times, an infinite horizon
    pre = PreModel()
    variable!(pre, 1)
    @test_throws IncorrectArgument time!(pre; ind0=1, indf=1)
    @test_throws IncorrectArgument time!(PreModel(); t0=0.0, tf=Inf)
    # a scalar for a variable of dimension 2
    ocp = build(ct_pre(; q=2, time=(t0=0.0, indf=1)))
    @test_throws IncorrectArgument final_time(ocp, 3.0)
    # a second definition, without replace=true
    pre = ct_pre()
    OCM.definition!(pre, BlockDefinition(:(a = 1)))
    @test_throws PreconditionError OCM.definition!(pre, BlockDefinition(:(a = 2)))
    OCM.definition!(pre, BlockDefinition(:(a = 2)); replace=true)
    @test definition(pre).expr == :(a = 2)
    # an expression as a definition: OCM keeps the statements of `@def`, and a parser of its
    # own brings its type of definition
    @test_throws MethodError OCM.definition!(ct_pre(), :(a = 1))
end

@testset "another result" begin
    # time points are named t0 and tf (CTModels: the value, or the component of the variable)
    ocp = build(ct_pre(; q=1, time=(t0=0, indf=1)))
    @test (initial_time_name(ocp), final_time_name(ocp)) == ("t0", "tf")
    @test variable_components(ocp)[final_time_index(ocp)] == "v"
    # fixed times are floating-point numbers (CTModels: the type given)
    @test initial_time(ocp) === 0.0
    # absent arguments are `nothing` (CTModels: empty objects)
    @test isnothing(control(build(ct_pre(; m=0))))
    # a pre-model is not a model
    @test !(PreModel <: AbstractModel)
    # nothing for a state not declared (CTModels: an error)
    @test isnothing(state_dimension(PreModel()))
    # no expression without an abstract definition (CTModels: an empty block)
    @test isnothing(expression(build(ct_pre())))
end

@testset "another result: constraints" begin
    # a label gives the declaration, with the bounds declared (CTModels: the tuple of the kind,
    # an out-of-place function, and the bounds after the merge)
    pre = ct_pre()
    constraint!(pre, :state; lb=[-4, -5], ub=[5, 6], label=:s)
    constraint!(pre, :state; rg=1, lb=-12, ub=13, label=:s1)
    ocp = build(pre; warn=false)
    d = constraint(ocp, :s1)
    @test d isa OCM.AbstractConstraintDeclaration
    @test (d.lb, d.ub) == ([-12], [13])
    # the constraints of a kind are a block, read with getters (CTModels: a tuple)
    b = state_constraints_box(ocp)
    @test b isa OCM.BoxBlock
    @test lower_bounds(b)[rows(b, :s1)] == [-4]
    # the rows of a label follow the range declared (CTModels: sorted)
    pre = ct_pre(; n=3)
    constraint!(pre, :state; rg=3:-1:1, lb=[3, 2, 1], label=:s)
    b = state_constraints_box(build(pre))
    @test component_indices(b)[rows(b, :s)] == [3, 2, 1]
    @test lower_bounds(b)[rows(b, :s)] == [3, 2, 1]
end

@testset "rejected by CTModels, accepted by OCM" begin
    # the setters come in any order
    pre = PreModel()
    time_dependence!(pre; autonomous=true)
    objective!(pre; mayer=(x0, xf, v) -> 0.0)
    dynamics!(pre, (r, t, x, u, v) -> (r.=x; nothing))
    state!(pre, 2)
    constraint!(pre, :state; rg=1, lb=0, label="string")
    variable!(pre, 1)
    time!(pre; t0=0, tf=1)
    ocp = build(pre)
    @test initial_time(ocp, 3.0) == 0.0                # a fixed time, with a variable
    # models are compared, reopened and edited
    @test build(PreModel(ocp)) == ocp
    @test isempty(constraints(remove_constraint(ocp, :string)))
    # the bounds keep their number type
    constraint!(pre, :state; rg=2, lb=big"0.1")
    @test eltype(lower_bounds(state_constraints_box(build(pre)))) == BigFloat
end

@testset "length of the variable given for a free time" begin
    pre = PreModel()
    variable!(pre, 2)
    time!(pre; t0=0, indf=1)
    state!(pre, 1)
    dynamics!(pre, (r, t, x, u, v) -> (r[1] = x))
    objective!(pre; mayer=(x0, xf, v) -> v[1])
    time_dependence!(pre; autonomous=true)
    ocp = build(pre)
    @test final_time(ocp, [1.0, 2.0]) === 1.0
    for v in ([1.0], [1.0, 2.0, 3.0], 1.0)
        @test_throws IncorrectArgument final_time(ocp, v)
    end
    @test initial_time(ocp, [1.0]) === 0.0     # fixed: the variable is not read
end
