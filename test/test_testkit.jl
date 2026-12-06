using OptimalControlModels.TestKit:
    TestKit, TestProblem, problem, problems, check_getters, check_round_trip,
    check_conventions, check_problem

@testset "every problem passes every checker" begin
    @test length(problems()) == 9
    for p in problems()
        issues = check_problem(problem(p))
        @test isempty(issues)
        isempty(issues) || foreach(i -> @info(p, i.reason), issues)
    end
    @test_throws IncorrectArgument problem(:nope)
end

@testset "checkers detect problems" begin
    ocp = with_logger(() -> build(problem(:goddard).pre), NullLogger())
    issues = check_getters(ocp, (state_dimension=4, criterion=:max, nope_getter=1))
    @test length(issues) == 2
    @test occursin("state_dimension returned 3, expected 4", issues[1].reason)
    # a dynamics that writes outside its buffer, a cost with a vector value
    pre = PreModel()
    time!(pre; t0=0, tf=1)
    state!(pre, 1)
    dynamics!(pre, (dx, t, x, u, v) -> (dx[2] = x; nothing))
    objective!(pre; mayer=(x0, xf, v) -> [xf])
    time_dependence!(pre; autonomous=true)
    issues = check_conventions(build(pre))
    @test length(issues) == 3   # dynamics, its piece, Mayer
    @test any(occursin("Mayer cost does not return", i.reason) for i in issues)
    @test check_round_trip(build(pre))
end
