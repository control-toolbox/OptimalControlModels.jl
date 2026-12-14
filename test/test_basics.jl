@testset "exceptions" begin
    # those of CTBase, the same objects
    X = CTBase.Exceptions
    for s in (:CTException, :IncorrectArgument, :PreconditionError, :NotImplemented)
        @test getfield(OCM, s) === getfield(X, s)
    end
    @test ParsingError === X.ParsingError && Issue === X.Issue
    @test !isdefined(OCM, :OCMException)
    e = IncorrectArgument("bad"; suggestion="fix", context="here")
    @test e isa CTException && (e.got, e.expected) == (nothing, nothing)
    # those of OCM, with every problem
    issues = [Issue("a"; suggestion="sa"), Issue("b"; context="cb")]
    for T in (InconsistentModel, InconsistentSolution)
        m = T(issues)
        @test m isa CTException && m.issues == issues
        @test m.msg == "2 inconsistencies found"
        @test T(issues[1:1]).msg == "1 inconsistency found"
        @test startswith(
            sprint(showerror, m),
            "$(nameof(T)): 2 inconsistencies found\n  1. a (sa)\n  2. b [cb]\n  context: ",
        )
    end
    # no empty line in the display of the statements that are not understood
    p = Basics.parsing_error(issues)
    @test p isa ParsingError && p.issues == issues
    @test (p.msg, p.suggestion) == ("2 statements are not understood", nothing)
    @test Basics.parsing_error(issues[1:1]).msg == "1 statement is not understood"
    msg = sprint(showerror, p)
    @test occursin("1. a", msg) && occursin("Hint: sa", msg) && occursin("Context: cb", msg)
    # amend: another suggestion or context, the other fields kept
    g = IncorrectArgument("bad"; got="1", expected="2", suggestion="fix")
    a = Basics.amend(g; context="there")
    @test (a.msg, a.got, a.expected, a.suggestion, a.context) ==
        ("bad", "1", "2", "fix", "there")
    n = NotImplemented("no f"; required_method="f(::T)", suggestion="add it", context="c")
    a = Basics.amend(n; suggestion="other")
    @test (a.msg, a.required_method, a.suggestion, a.context) ==
        ("no f", "f(::T)", "other", "c")
    a = Basics.amend(PreconditionError("late"; reason="why"); context="here")
    @test a isa PreconditionError && (a.reason, a.context) == ("why", "here")
end

# an error thrown by a function of the user, inside a message: on one line
@testset "an error in the text of another" begin
    text = Basics.error_text
    e = IncorrectArgument("inner"; got="1", suggestion="s")
    @test text(e) == "IncorrectArgument: inner; got: 1; suggestion: s"
    @test text(PreconditionError("late"; reason="why")) ==
        "PreconditionError: late; reason: why"
    @test text(Basics.parsing_error([Issue("a"), Issue("b")])) ==
        "ParsingError: 2 statements are not understood; a; b"
    @test text(InconsistentModel([Issue("a")])) ==
        sprint(showerror, InconsistentModel([Issue("a")]))
    @test text(ErrorException("x")) == "x"
    ocp = build(OCM.TestKit.problem(:double_integrator_energy).pre)
    i = try
        Solution(ocp; state=t -> throw(e), control=t -> 0.0, objective=0.0, successful=true)
        nothing
    catch err
        err.issues
    end
    @test any(x -> endswith(x.msg, text(e)), i) && !any(x -> occursin('\n', x.msg), i)
end

# the traits of a model type written before v0.3, as values: an error, not a false answer
struct ValueTraitsModel <: AbstractModel end
OCM.Models.time_dependence(::ValueTraitsModel) = Autonomous()
OCM.Models.control_dependence(::ValueTraitsModel) = WithControl()
OCM.Models.variable_dependence(::ValueTraitsModel) = NoVariable()
OCM.Models.parameter_dependence(::ValueTraitsModel) = NoParameter()
# a model type without methods for the traits: the predicates say so, the display does without
struct NoTraitsModel <: AbstractModel end
@testset "traits not given" begin
    @test_throws NotImplemented is_autonomous(NoTraitsModel())
    @test OCM.Display._is_autonomous(NoTraitsModel()) === false
    @test_throws "is not a type" OCM.Display._is_autonomous(ValueTraitsModel())
end

@testset "traits given as values" begin
    for f in (
        is_autonomous,
        is_nonautonomous,
        has_control,
        is_control_free,
        has_variable,
        has_parameter,
    )
        @test_throws "is not a type" f(ValueTraitsModel())
        ocp = build(OCM.TestKit.problem(:double_integrator_energy).pre)
        @test @inferred(f(ocp)) === f(typeof(ocp)) === @inferred(f(typeof(ocp)))
        @test allocs(f, ocp) == 0
    end
end

@testset "traits and predicates" begin
    @test is_autonomous(Autonomous())
    @test !is_autonomous(NonAutonomous())
    @test is_nonautonomous(NonAutonomous())
    @test has_control(WithControl()) && !has_control(ControlFree())
    @test is_control_free(ControlFree())
    @test has_variable(WithVariable()) && !has_variable(NoVariable())
    @test has_parameter(WithParameter()) && !has_parameter(NoParameter())
    @test Autonomous <: TimeDependence && NonAutonomous <: TimeDependence
    @test WithControl <: ControlDependence && ControlFree <: ControlDependence
    @test WithVariable <: VariableDependence && NoVariable <: VariableDependence
    @test WithParameter <: ParameterDependence && NoParameter <: ParameterDependence
    @test @inferred(is_autonomous(Autonomous()))
    # those of CTBase, the same objects
    T = CTBase.Traits
    for s in (
        :TimeDependence,
        :Autonomous,
        :NonAutonomous,
        :ControlDependence,
        :WithControl,
        :ControlFree,
        :VariableDependence,
        :WithVariable,
        :NoVariable,
        :time_dependence,
        :control_dependence,
        :variable_dependence,
        :is_autonomous,
        :is_nonautonomous,
        :has_control,
        :is_control_free,
        :has_variable,
    )
        @test getfield(OCM, s) === getfield(T, s)
    end
end

# the same text when the type of the exception is not known to the compiler
# an exception of another package of the organisation
struct OddError <: CTException
    msg::String
    suggestion::Union{Nothing,String}
    context::Union{Nothing,String}
end

@testset "the text of an error, static" begin
    @test Basics.error_text(OddError("a", "s", nothing)) == "OddError: a; suggestion: s"
    text, full = Basics.static_error_text, Basics.error_text
    for e in (
        IncorrectArgument("a"; got="1", expected="2", suggestion="s", context="c"),
        PreconditionError("b"; reason="why", suggestion="s", context="c"),
        NotImplemented("n"; required_method="f(x)", suggestion="s", context="c"),
        Basics.parsing_error([Issue("a"), Issue("b")]),
        InconsistentModel([Issue("a")]),
        InconsistentSolution([Issue("a")]),
        ErrorException("x"),
        ArgumentError("bad"),
    )
        @test text(e) == full(e)
        @test (@inferred text(e)) isa String
    end
    caught(f) =
        try
            f()
        catch e
            e
        end
    @test startswith(text(caught(() -> sqrt(-1.0))), "DomainError: sqrt was called with")
    # what is wrong is said for the usual errors
    @test text(caught(() -> [1, 2][3])) == "BoundsError: no element at index (3,)"
    @test text(BoundsError()) == "BoundsError"
    @test text(caught(() -> sin("a"))) ==
        "MethodError: no method matching sin for these arguments"
    @test text(caught(() -> eval(:not_there))) == "UndefVarError: `not_there` not defined"
    @test text(caught(() -> Dict(:a => 1)[:b])) == "KeyError: key b not found"
    @test text(caught(() -> Int(0.5))) == "InexactError: in Int64"
    @test text(DivideError()) == "DivideError"
    @test text(ErrorException(SubString("a bad one", 3, 5))) == "bad"
    @test text(ErrorException("")) == "ErrorException"
    # the sizes of a product
    m = text(caught(() -> ones(2, 3) * ones(2)))
    @test startswith(m, "DimensionMismatch: ") && occursin("3", m) && !occursin("…", m)
    @test text(
        DimensionMismatch(LazyString("n = ", 2, ", ", :x, ", ", 0.5, ", ", (1, 2), [1]))
    ) == "DimensionMismatch: n = 2, x, 0.5, (1, 2)…"
end
