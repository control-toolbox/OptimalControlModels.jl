@testset "aliases" begin
    @test Dimension === Int
    @test ctNumber === Real
end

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
