# Reading and writing a pre-model through functions, extension arguments, removal and
# copy (review findings 3, 4, 27; D-A undone).
module ExtensionArguments

using OptimalControlModels
using OptimalControlModels: Arguments

# A parameter λ: constant, and a parameter of the problem.
struct ParameterArgument <: OptimalControlModels.AbstractArgument
    name::String
    components::Vector{String}
end
function Base.:(==)(a::ParameterArgument, b::ParameterArgument)
    return a.name == b.name && a.components == b.components
end
function Base.hash(a::ParameterArgument, h::UInt)
    return hash(a.components, hash(a.name, hash(:ParameterArgument, h)))
end
Arguments.parameter_dependence(::ParameterArgument) = WithParameter

# the trait given as a value, as before v0.3: refused, and not taken for no parameter
struct ValueParameter <: OptimalControlModels.AbstractArgument
    name::String
    components::Vector{String}
end
Arguments.parameter_dependence(::ValueParameter) = WithParameter()

# A time-dependent extension argument (a disturbance w(t)), not a parameter.
struct Disturbance <: OptimalControlModels.AbstractArgument
    name::String
    components::Vector{String}
end
Arguments.is_time_dependent(::Disturbance) = true

end # module

using .ExtensionArguments: ParameterArgument, ValueParameter, Disturbance

mayer_of(pre) = OCM.find_term(objective(pre), OCM.MayerTerm).g

function pre_with(; parameter=true)
    pre = PreModel()
    time!(pre; t0=0, tf=1)
    state!(pre, 1)
    control!(pre, 1)
    parameter && argument!(pre, :parameter, ParameterArgument("λ", ["λ"]))
    dynamics!(pre, (dx, t, x, u, v, λ) -> (dx[1]=λ * u; nothing))
    objective!(pre; mayer=(x0, xf, v, λ) -> xf)
    time_dependence!(pre; autonomous=true)
    return pre
end

@testset "exports (D-A undone)" begin
    for s in (:Model, :AbstractModel, :Issue, :name, :dimension, :components, :arguments)
        @test Base.isexported(OCM, s)
    end
end

# finding 25 of the independent review of v0.1.0
@testset "check_supported with a parameter" begin
    ocp = build(pre_with())
    @test occursin("extension argument :parameter", only(unsupported_members(ocp)).msg)
    @test_throws IncorrectArgument check_supported(ocp)
    @test check_supported(ocp; arguments=(:parameter,)) === nothing
end

# finding 24 of the independent review of v0.1.0
@testset "check_conventions with a parameter" begin
    TK = OCM.TestKit
    ocp = build(pre_with())
    @test isempty(TK.check_conventions(ocp))
    @test TK.sample_arguments(OCM.PathShape(), ocp) == (0.5, 0.5, 0.5, nothing, 0.5)
    @test TK.sample_arguments(OCM.EndpointShape(), ocp) == (0.25, 0.75, nothing, 0.5)
    # a callback that ignores the parameter is caught
    pre = pre_with()
    objective!(pre; mayer=(x0, xf, v) -> xf, replace=true)
    issues = TK.check_conventions(build(pre))
    @test length(issues) == 1 && occursin("Mayer cost threw MethodError", issues[1].msg)
end

# finding 3 of the independent review of v0.1.0
@testset "extension arguments" begin
    pre = pre_with()
    @test OCM.is_declared(pre, :parameter)
    @test_throws PreconditionError argument!(pre, :parameter, ParameterArgument("μ", ["μ"]))
    @test_throws IncorrectArgument argument!(pre, :state, ParameterArgument("μ", ["μ"]))
    @test_throws IncorrectArgument argument!(pre, :mu, ParameterArgument("x", ["x"]))     # name taken
    @test_throws IncorrectArgument argument!(pre, :mu, ParameterArgument("μ", String[])) # dimension 0
    argument!(pre, :w, Disturbance("w", ["w"]))
    @test keys(extension_arguments(pre)) == (:parameter, :w)
    remove_argument!(pre, :w)
    @test_throws PreconditionError remove_argument!(pre, :w)
    @test_throws IncorrectArgument remove_argument!(pre, :control)
    ocp = build(pre)
    @test has_parameter(ocp) && parameter_dependence(ocp) === WithParameter
    @test !has_parameter(build(pre_with(; parameter=false)))
    old = pre_with(; parameter=false)
    argument!(old, :parameter, ValueParameter("μ", ["μ"]))
    @test occursin("is WithParameter(), not a type", only(reasons(old)))
    @test_throws InconsistentModel build(old)
    @test OCM.argument(ocp, :parameter) == ParameterArgument("λ", ["λ"])
    @test OCM.argument(ocp, :state) === state(ocp) && OCM.argument(ocp, :nope) === nothing
    @test extension_arguments(ocp) == (parameter=ParameterArgument("λ", ["λ"]),)
    @test (@inferred arguments(ocp))[end] isa ParameterArgument
    @test @inferred(arguments(build(pre_with(; parameter=false)))) isa Tuple
    getpar(o) = OCM.argument(o, :parameter)
    @test @inferred(getpar(ocp)) isa ParameterArgument
    # round trip and hash
    @test build(PreModel(ocp)) == ocp && hash(build(PreModel(ocp))) == hash(ocp)
    # replace keeps the position
    pre = pre_with()
    argument!(pre, :w, Disturbance("w", ["w"]))
    argument!(pre, :parameter, ParameterArgument("μ", ["μ"]); replace=true)
    @test keys(extension_arguments(pre)) == (:parameter, :w)
    # display: one line per extension argument; time dependence by dispatch
    pre = pre_with()
    argument!(pre, :w, Disturbance("w", ["w"]))
    dynamics!(pre, (dx, t, x, u, v, λ, w) -> nothing; replace=true)
    text = sprint(show, MIME"text/plain"(), build(pre))
    @test occursin("\n  parameter  λ ∈ R", text)
    @test occursin("\n  w          w(t) ∈ R", text)
    @test occursin("f(x(t), u(t), λ, w(t))", text)
    @test occursin("\n  parameter  λ ∈ R", sprint(show, MIME"text/plain"(), pre))
    @test occursin("g(x(t0), x(tf), λ, w)", text)     # end points: no (t)
    # long keys keep a space before the name
    argument!(pre, :disturbance_two, Disturbance("z", ["z"]))
    @test occursin("\n  disturbance_two z(t) ∈ R", sprint(show, MIME"text/plain"(), pre))
    # removing a base part: the right advice
    e = try
        remove_argument!(pre, :state)
    catch e
        e
    end
    @test e isa IncorrectArgument && occursin("replace=true", e.suggestion)
    e = try
        remove_argument!(pre, :control)
    catch e
        e
    end
    @test occursin("remove_control!", e.suggestion)
    @test OCM.argument(pre, :time) == OCM.TimeArgument("t")
end

# finding 4 of the independent review of v0.1.0
@testset "getters of a pre-model" begin
    pre = PreModel()
    for f in (
        times,
        state,
        control,
        variable,
        time_points,
        dynamics_declaration,
        objective,
        time_dependence,
        time_name,
    )
        @test f(pre) === nothing
    end
    @test definition(pre) == OCM.EmptyDefinition()
    @test constraint_labels(pre) == Symbol[] && constraint(pre, :c) === nothing
    @test time_point(pre, :t0) === nothing
    @test extension_arguments(pre) == NamedTuple()
    pre = pre_with()
    time_point!(pre, :τ; t=0.5)
    constraint!(pre, :control; lb=0, label=:c)
    @test name(state(pre)) == "x" && time_name(pre) == "t"
    @test [name(p) for p in time_points(pre)] == ["t0", "tf", "τ"]
    @test time_point(pre, "τ") == OCM.FixedTime("τ", 0.5) && time_point(pre, :σ) === nothing
    @test criterion(objective(pre)) === :min
    @test time_dependence(pre) === Autonomous
    @test dynamics_declaration(pre) isa OCM.FullDynamics
    # constraint(pre, label) is a copy
    constraint(pre, :c).lb[1] = -3.0
    @test constraint(pre, :c).lb == [0.0]
    # writers of forms and terms
    pre2 = PreModel()
    g = (x0, xf, v) -> xf[1]
    objective!(pre2, :max, OCM.MayerTerm(g))
    @test criterion(objective(pre2)) === :max && mayer_of(pre2) === g
    @test_throws PreconditionError objective!(pre2, :min, OCM.MayerTerm(g))
    @test_throws IncorrectArgument objective!(pre2, :sup, OCM.MayerTerm(g); replace=true)
    @test_throws IncorrectArgument objective!(
        PreModel(), :min, OCM.MayerTerm(g), OCM.MayerTerm((x0, xf, v) -> 0)
    )
    # a partial form given as an object is copied
    d = OCM.PartialDynamics(Pair{UnitRange{Int},Any}[(1:1) => (dx, t, x, u, v) -> nothing])
    p3 = PreModel()
    state!(p3, 2)
    dynamics!(p3, d)
    dynamics!(p3, 2, (dx, t, x, u, v) -> nothing)
    @test length(d.parts) == 1
    f! = (dx, t, x, u, v) -> nothing
    dynamics!(pre2, OCM.FullDynamics(f!))
    @test dynamics_declaration(pre2) == OCM.FullDynamics(f!)
    ocp = build(pre_with())
    @test dynamics_declaration(ocp) isa OCM.FullDynamics
end

# finding 27 of the independent review of v0.1.0
@testset "removal and copy" begin
    pre = pre_with(; parameter=false)
    variable!(pre, 1, "w")
    time_point!(pre, :τ; ind=1)
    constraint!(pre, :control; lb=0, label=:c)
    remove_time_point!(pre, :τ)
    @test time_point(pre, :τ) === nothing
    @test_throws PreconditionError remove_time_point!(pre, :τ)
    remove_variable!(pre)
    @test !OCM.is_declared(pre, :variable)
    @test_throws PreconditionError remove_variable!(pre)
    remove_control!(pre)
    @test !OCM.is_declared(pre, :control)
    @test any(occursin("need the control", i.msg) for i in validate(pre))
    @test_throws PreconditionError remove_control!(pre)
    # copy shares no mutable state
    pre = pre_with()
    dynamics!(pre, 1, (dx, t, x, u, v, λ) -> nothing; replace=true)
    time_point!(pre, :τ; t=0.5)
    constraint!(pre, :control; lb=0, label=:c)
    p2 = copy(pre)
    remove_constraint!(p2, :c)
    remove_time_point!(p2, :τ)
    remove_argument!(p2, :parameter)
    dynamics!(p2, 1, (dx, t, x, u, v) -> nothing; replace=true)
    @test :c in constraint_labels(pre) && time_point(pre, :τ) !== nothing
    @test OCM.is_declared(pre, :parameter) && length(dynamics_declaration(pre).parts) == 1
    @test dynamics_declaration(pre).parts !== dynamics_declaration(p2).parts
    q = pre_with()
    @test build(copy(q)) == build(q)
    @test copy(PreModel()) isa PreModel      # nothing declared
end
