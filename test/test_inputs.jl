# Setter correctness: merge warnings, row order of box labels, bounds, inputs
# (review findings 18, 20, 21, 22).

function in_pre(; n=3)
    pre = PreModel()
    time!(pre; t0=0, tf=1)
    state!(pre, n)
    control!(pre, 1)
    dynamics!(pre, (dx, t, x, u, v) -> (dx.=0; nothing))
    objective!(pre; mayer=(x0, xf, v) -> xf[1])
    time_dependence!(pre; autonomous=true)
    return pre
end

# finding 18 of the independent review of v0.1.0
@testset "merge warnings at the first build only" begin
    pre = in_pre()
    constraint!(pre, :state; rg=1, lb=0, label=:a)
    constraint!(pre, :state; rg=1, ub=1, label=:b)
    constraint!(pre, :control; lb=-1, label=:p)
    ocp = @test_logs (:warn, r"merged on component x₁") build(pre)
    @test_logs min_level = Logging.Warn build(pre; warn=false)
    ocp2 = @test_logs min_level = Logging.Warn update_constraint(ocp, :p; ub=2)
    @test_logs min_level = Logging.Warn rebuild(identity, ocp2)
    @test row_labels(state_constraints_box(ocp2)) == [[:a, :b]]
end

# finding 20 of the independent review of v0.1.0
@testset "rows of a box label in declaration order" begin
    pre = in_pre()
    constraint!(pre, :state; rg=3:-1:1, lb=[30, 20, 10], label=:c)
    ocp = build(pre)
    b = state_constraints_box(ocp)
    @test lower_bounds(b)[rows(b, :c)] == constraint(ocp, :c).lb == [30.0, 20.0, 10.0]
    @test component_indices(b)[rows(b, :c)] == [3, 2, 1]
end

# finding 21 of the independent review of v0.1.0
@testset "bounds" begin
    pre = in_pre()
    @test_throws IncorrectArgument constraint!(pre, :state; rg=1, lb=Inf)
    @test_throws IncorrectArgument constraint!(pre, :state; rg=1, ub=-Inf)
    @test_throws IncorrectArgument constraint!(pre, :state; rg=1, lb=-Inf)
    @test_throws IncorrectArgument constraint!(
        pre, :state; rg=1:2, lb=[-Inf, -Inf], ub=[Inf, Inf]
    )
    constraint!(pre, :state; rg=1:2, lb=[-Inf, 0], label=:half)          # one finite bound: fine
    constraint!(pre, :state; rg=3, lb=Real[big"0.1"], label=:big)
    @test eltype(constraint(pre, :big).lb) == BigFloat
    constraint!(pre, :control; lb=Real[1.0f0], label=:mixed)
    @test eltype(constraint(pre, :mixed).lb) == Float32
end

# finding 22 of the independent review of v0.1.0
@testset "setter inputs" begin
    pre = PreModel()
    # 1. callbacks
    @test_throws IncorrectArgument dynamics!(pre, 1)
    @test_throws IncorrectArgument objective!(pre; mayer=1)
    @test_throws IncorrectArgument objective!(pre; lagrange="f")
    # 2. components: a string is not a list of names
    @test_throws IncorrectArgument state!(pre, 2, "x", "ab")
    state!(pre, 2, "x", ("a", "b"))
    @test components(state(pre)) == ("a", "b")
    # 3. empty names
    @test_throws IncorrectArgument control!(pre, 1, "")
    @test_throws IncorrectArgument control!(pre, 2, "u", ["", "w"])
    @test_throws IncorrectArgument time!(pre; t0=0, tf=1, time_name="")
    time!(pre; t0=0.0f0, tf=1)
    # 5. t0 and tf of one type
    @test OCM.initial_point(times(pre)) isa OCM.FixedTime{Float32}
    @test OCM.final_point(times(pre)) isa OCM.FixedTime{Float32}
    @test_throws IncorrectArgument time_point!(pre, "", t=0.5)
    @test_throws IncorrectArgument dynamics!(pre, 1:2, 3.0)
    @test_throws IncorrectArgument constraint!(pre, :path; f=1, lb=0)
    # 4. kinds and labels as strings
    constraint!(pre, "state"; rg=1, lb=0, label="s")
    @test :s in constraint_labels(pre)
    update_constraint!(pre, "s"; ub=1)
    @test constraint(pre, :s).ub == [1.0]
    remove_constraint!(pre, "s")
    @test isempty(constraint_labels(pre))
    # 6. a scalar for a vector variable
    pre = in_pre(; n=1)
    variable!(pre, 2, "w")
    time!(pre; t0=0, indf=1, replace=true)
    ocp = build(pre)
    @test final_time(ocp, [3.0, 1.0]) == 3.0
    @test_throws IncorrectArgument final_time(ocp, 3.0)
    pre = in_pre(; n=1)
    variable!(pre, 1, "tf")
    time!(pre; t0=0, indf=1, replace=true)
    @test final_time(build(pre), 3.0) == 3.0
end

# from the review of pull request #18
@testset "merge warnings of the editing functions, overflow of the bounds" begin
    # editing reports only the merges it creates
    pre = PreModel()
    time!(pre; t0=0, tf=1)
    state!(pre, 2)
    control!(pre, 1)
    dynamics!(pre, (dx, t, x, u, v) -> (dx.=0; nothing))
    objective!(pre, :min; mayer=(x0, xf, v) -> 0.0)
    time_dependence!(pre; autonomous=true)
    constraint!(pre, :state; rg=1, lb=0, label=:a)
    constraint!(pre, :state; rg=1, ub=5, label=:b)
    ocp = (@test_logs (:warn,) build(pre))
    ocp2 = @test_logs add_constraint(ocp, :state; rg=2, lb=-1, label=:c)          # merge a,b known
    @test_logs (:warn,) add_constraint(ocp2, :state; rg=2, ub=1, label=:d)        # new merge c,d
    # overflow of the common float type
    @test_throws IncorrectArgument time!(PreModel(); t0=Float16(0), tf=100000)
    pre = PreModel()
    time!(pre; t0=0, tf=1)
    state!(pre, 1)
    @test_throws IncorrectArgument constraint!(pre, :state; rg=1, lb=Float16(0), ub=100000)
    # interior fixed times share the float type of t0, tf
    pre = PreModel()
    time!(pre; t0=0.0f0, tf=1.0f0)
    time_point!(pre, :τ; t=0.5)
    @test time_point(pre, :τ).value isa Float32
    pre = PreModel()
    time!(pre; t0=0, tf=1)
    time_point!(pre, :τ; t=0.5)
    time!(pre; t0=0.0f0, tf=1.0f0, replace=true)
    @test time_point(pre, :τ).value isa Float32
    # empty labels and kinds
    pre = PreModel()
    time!(pre; t0=0, tf=1)
    state!(pre, 1)
    @test_throws IncorrectArgument constraint!(pre, "state"; rg=1, lb=0, label="")
    @test_throws IncorrectArgument constraint!(pre, ""; rg=1, lb=0)
end

@testset "scalar v read only for a free time" begin
    pre = PreModel()
    variable!(pre, 2)
    time!(pre; t0=0, indf=1)
    state!(pre, 1)
    control!(pre, 1)
    dynamics!(pre, (dx, t, x, u, v) -> (dx.=0; nothing))
    objective!(pre, :min; mayer=(x0, xf, v) -> 0.0)
    time_dependence!(pre; autonomous=true)
    ocp = build(pre)
    @test initial_time(ocp, 0.0) == 0.0
    @test_throws IncorrectArgument final_time(ocp, 0.0)
    @test final_time(ocp, [3.0, 4.0]) == 3.0
end
