# Reports on declarations that no longer fit together, and errors of rare calls.
reasons(pre) = [i.reason for i in validate(pre)]
function complete(; q=0, kw...)
    pre = PreModel()
    q > 0 && variable!(pre, q)
    time!(pre; kw...)
    state!(pre, 1)
    dynamics!(pre, (dx, t, x, u, v) -> (dx[1]=x; nothing))
    objective!(pre; mayer=(x0, xf, v) -> xf)
    time_dependence!(pre; autonomous=true)
    return pre
end

@testset "free times after a change of the variable" begin
    pre = complete(; q=2, t0=0, indf=2)
    @test isempty(validate(pre))
    variable!(pre, 1; replace=true)
    @test any(contains("index 2, outside the variable of dimension 1"), reasons(pre))
    @test occursin("free (index 2)", sprint(show, MIME"text/plain"(), pre))
    remove_variable!(pre)
    @test any(contains("free but no variable"), reasons(pre))
    @test_throws InconsistentModel build(pre)
end

@testset "interior points" begin
    pre = complete(; t0=0, tf=1)
    time_point!(pre, "τ"; t=0.5)
    @test isempty(validate(pre))
    @test final_time(build(pre)) == 1
end

@testset "remove_argument! on another part" begin
    for (key, text) in (
        (:control, "remove_control!"),
        (:variable, "remove_variable!"),
        (:constraints, "remove_constraint!"),
        (:state, "replace=true"),
    )
        e = try
            remove_argument!(PreModel(), key)
        catch e
            e
        end
        @test e isa IncorrectArgument
        @test occursin(text, e.suggestion)
    end
    @test isnothing(OCM.argument(PreModel(), :parameter))
end

@testset "a test problem that does not build" begin
    tp = OCM.TestKit.problem(first(OCM.TestKit.problems()))
    broken = OCM.TestKit.TestProblem(
        (f === :pre ? PreModel() : getfield(tp, f) for f in fieldnames(typeof(tp)))...
    )
    issues = OCM.TestKit.check_problem(broken)
    @test length(issues) == 1 && occursin("build threw", issues[1].reason)
end
