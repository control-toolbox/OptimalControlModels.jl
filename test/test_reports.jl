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

@testset "display of one block, of one declaration" begin
    pre = complete(; t0=0, tf=1)
    constraint!(pre, :state; lb=0, ub=1, label=:box)
    constraint!(pre, :path; f=(r, t, x, u, v) -> (r[1]=x; nothing), lb=0, label=:p)
    ocp = build(pre)
    long(x) = sprint(show, MIME"text/plain"(), x)
    b, c = state_constraints_box(ocp), path_constraints_nl(ocp)
    @test startswith(long(b), "Constraints of kind :state (1 row)")
    @test occursin("0.0 ≤ x₁(t) ≤ 1.0", long(b))
    @test occursin("0.0 ≤ c(t, x(t), u(t), v)", long(c))
    @test sprint(show, b) == "BoxBlock(:state, 1 row)"
    @test sprint(show, c) == "NonlinearBlock(:path, 1 row)"
    d = constraint(ocp, :box)
    @test startswith(long(d), "Constraint of kind :state, all components, 0.0 ≤ ")
    @test sprint(show, d) == "BoxDeclaration(:state)"
    @test sprint(show, constraint(ocp, :p)) == "NonlinearDeclaration(:path)"
end

@testset "editing a model with labels and kinds as strings" begin
    ocp = build(complete(; t0=0, tf=1))
    ocp1 = add_constraint(ocp, "state"; lb=0, label="box")
    @test constraint_labels(ocp1) == [:box]
    @test constraint_bounds(update_constraint(ocp1, "box"; lb=2), :box) == ([2], [Inf])
    @test remove_constraint(ocp1, "box") == ocp
end

@testset "traits of a model type" begin
    T = typeof(build(complete(; t0=0, tf=1)))
    @test parameter_dependence(T) === NoParameter()
    @test time_dependence(T) === Autonomous()
end
