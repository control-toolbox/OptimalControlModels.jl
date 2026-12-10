@testset "exceptions" begin
    e = IncorrectArgument("bad"; suggestion="fix", context="here")
    @test e isa OCMException
    @test (e.reason, e.suggestion, e.context) == ("bad", "fix", "here")
    msg = sprint(showerror, e)
    @test occursin("IncorrectArgument: bad", msg)
    @test occursin("suggestion: fix", msg)
    @test occursin("context: here", msg)
    p = PreconditionError("late")
    @test p isa OCMException
    @test p.suggestion == "" && p.context == ""
    @test sprint(showerror, p) == "PreconditionError: late"
    issues = [Issue("a"; suggestion="sa"), Issue("b"; context="cb")]
    m = InconsistentModel(issues)
    @test m isa OCMException
    @test m.issues == issues
    @test m.reason == "2 inconsistencies found"
    @test InconsistentModel(issues[1:1]).reason == "1 inconsistency found"
    msg = sprint(showerror, m)
    @test occursin("1. a (sa)", msg)
    @test occursin("2. b [cb]", msg)
    @test_throws IncorrectArgument throw(e)
    # got and expected, shown when set
    @test e.got == "" && e.expected == ""
    g = IncorrectArgument("bad"; got="1", expected="2", suggestion="fix")
    @test (g.got, g.expected) == ("1", "2")
    @test sprint(showerror, g) ==
        "IncorrectArgument: bad\n  got: 1\n  expected: 2\n  suggestion: fix"
    # a missing method of an extension interface
    n = NotImplemented("no f"; required_method="f(::T)", suggestion="add it", context="c")
    @test n isa OCMException
    @test (n.reason, n.required_method, n.suggestion, n.context) ==
        ("no f", "f(::T)", "add it", "c")
    @test sprint(showerror, n) ==
        "NotImplemented: no f\n  required method: f(::T)\n  suggestion: add it\n  context: c"
    @test sprint(showerror, NotImplemented("no f")) == "NotImplemented: no f"
    # amend: another suggestion or context, the other fields kept
    a = OptimalControlModels.Basics.amend(g; context="there")
    @test (a.got, a.expected, a.suggestion, a.context) == ("1", "2", "fix", "there")
    a = OptimalControlModels.Basics.amend(n; suggestion="other")
    @test (a.required_method, a.suggestion, a.context) == ("f(::T)", "other", "c")
    a = OptimalControlModels.Basics.amend(p; context="here")
    @test a isa PreconditionError && a.context == "here"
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
end
