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
