using OptimalControlModels.TestKit: TestKit, problem, problems
using OptimalControlModels.Constraints: BoxBlock, NonlinearBlock

# Getters of the expected-values tables, by name; `n_dynamics_parts` is derived.
function getter(s::Symbol)
    return if s === :n_dynamics_parts
        (ocp -> length(dynamics_parts(ocp)))
    else
        getfield(OptimalControlModels, s)
    end
end

build_quiet(pre) = with_logger(NullLogger()) do
    return build(pre)
end

@testset "test problems: build, getters, round trip" begin
    for p in problems()
        tp = problem(p)
        ocp = build_quiet(tp.pre)
        @testset "$p" begin
            @test ocp isa Model && ocp isa AbstractModel
            for (g, val) in pairs(tp.expected)
                @test getter(g)(ocp) == val
            end
            # round trip
            @test build_quiet(PreModel(ocp)) == ocp
            @test hash(build_quiet(PreModel(ocp))) == hash(ocp)
            # reopening does not share mutable state
            pre = PreModel(ocp)
            constraint!(pre, :path; f=(r, t, x, u, v) -> nothing, lb=0, label=:extra)
            @test !(:extra in constraint_labels(ocp))
        end
    end
end

@testset "build: every issue at once" begin
    pre = PreModel()
    state!(pre, 3)
    dynamics!(pre, 1, (dx, t, x, u, v) -> nothing)
    constraint!(pre, :state; rg=3, lb=1, label=:a)
    constraint!(pre, :state; rg=3, ub=0, label=:b)
    err = try
        build(pre)
    catch e
        e
    end
    @test err isa InconsistentModel
    rs = [i.msg for i in err.issues]
    @test any(occursin("time is not declared", r) for r in rs)
    @test any(occursin("objective is not declared", r) for r in rs)
    @test any(occursin("time_dependence is not declared", r) for r in rs)
    @test any(occursin("rows [2, 3]", r) for r in rs)
    @test any(occursin("empty intersection", r) for r in rs)
    @test length(err.issues) == length(validate(pre)) == 5
    @test occursin("5 inconsistencies", sprint(showerror, err))
end

@testset "build: dimension changes checked again" begin
    pre = problem(:double_integrator_time).pre
    variable!(pre, 1, "w"; replace=true)
    @test isempty(validate(pre))
    remove_variable!(pre)    # simulate a removal
    @test any(occursin("free but no variable", i.msg) for i in validate(pre))
    pre = problem(:free_times).pre
    variable!(pre, 1, "T"; replace=true)    # index 2 is now outside
    @test any(occursin("outside the variable", i.msg) for i in validate(pre))
    @test_throws InconsistentModel build(pre)
    pre = problem(:partial_dynamics).pre
    state!(pre, 4; replace=true)
    @test any(occursin("rows [4]", i.msg) for i in validate(pre))
end

@testset "getters: values" begin
    ocp = build_quiet(problem(:goddard).pre)
    @test_throws PreconditionError final_time(ocp)
    @test final_time(ocp, 2.5) == 2.5
    @test final_time(ocp, [2.5]) == 2.5
    @test initial_time(ocp) == 0.0 && initial_time(ocp, nothing) == 0.0
    @test_throws PreconditionError initial_time_index(ocp)
    @test initial_time_name(ocp) == "t0" && final_time_name(ocp) == "tf"
    @test has_fixed_initial_time(ocp) && !has_fixed_final_time(ocp)
    @test_throws PreconditionError lagrange(ocp)
    @test mayer(ocp)([1, 0, 1], [1.2, 0, 0.6], 0.2) == 1.2
    @test state(ocp).name == "x" && control(ocp).name == "u" && variable(ocp).name == "tf"
    @test arguments(ocp)[1].name == "t" && length(arguments(ocp)) == 4
    blk = state_constraints_box(ocp)
    @test blk isa BoxBlock
    @test blk.indices == [1, 2, 3] && blk.lb == [1.0, 0.0, 0.6] && blk.ub == [Inf, 0.1, 1.0]
    @test constraint(ocp, :v_box).ub == [0.1]
    @test_throws PreconditionError constraint(ocp, :nope)
    @test !has_constraints(ocp, :path)
    @test path_constraints_nl(ocp) isa NonlinearBlock
    @test dim_constraints(ocp, :path) == 0
    @test !has_abstract_definition(ocp)
    @test definition(ocp) isa OptimalControlModels.EmptyDefinition
    # dynamics
    dx = zeros(3)
    dynamics(ocp)(dx, 0.0, [1.0, 0.0, 1.0], 0.5, 1.0)
    @test dx ≈ [0.0, -1 + 3.5 * 0.5, -2 * 3.5 * 0.5]
    # traits as compile-time constants
    @test is_autonomous(typeof(ocp)) &&
        has_control(typeof(ocp)) &&
        has_variable(typeof(ocp))
    @test !has_parameter(ocp)
    @test time_dependence(ocp) === Autonomous
    @test control_dependence(ocp) === WithControl
    @test variable_dependence(ocp) === WithVariable
    # merging aliases
    ocp = build_quiet(problem(:all_constraints).pre)
    blk = state_constraints_box(ocp)
    @test blk.labels == [[:x_box], [:x_box, :x2_box]]
    @test blk.lb == [-10.0, -1.0] && blk.ub == [10.0, 10.0]
    @test_logs (:warn, r"merged") build(problem(:all_constraints).pre)
    p = path_constraints_nl(ocp)
    @test p.labels == [[:mixed], [:u_nl], [:u_nl]]
    val = zeros(3)
    p.f!(val, 0.0, [0.5, 0.0], [0.25, 0.75], [0.0, 0.0])
    @test val == [0.75, 0.25, 0.75]
end

# Wrappers with constant kind symbols, as a consumer writes them.
get_path(ocp) = constraint_block(ocp, :path)
get_state_box(ocp) = constraint_block(ocp, :state)

@testset "type stability" begin
    for p in problems()
        ocp = build_quiet(problem(p).pre)
        @inferred state_dimension(ocp)
        @inferred control_dimension(ocp)
        @inferred variable_dimension(ocp)
        @inferred criterion(ocp)
        @inferred has_mayer_cost(ocp)
        @inferred has_lagrange_cost(ocp)
        @inferred is_autonomous(ocp)
        @inferred has_control(ocp)
        @inferred has_variable(ocp)
        @inferred has_free_final_time(ocp)
        @inferred dynamics(ocp)
        @inferred constraints(ocp)
        @inferred path_constraints_nl(ocp)
        @inferred boundary_constraints_nl(ocp)
        @inferred state_constraints_box(ocp)
        @inferred control_constraints_box(ocp)
        @inferred variable_constraints_box(ocp)
        @inferred dim_path_constraints_nl(ocp)
        @inferred get_path(ocp)
        @inferred get_state_box(ocp)
        @inferred initial_time(ocp, ones(max(1, variable_dimension(ocp))))
        has_mayer_cost(ocp) && @inferred mayer(ocp)
        has_lagrange_cost(ocp) && @inferred lagrange(ocp)
    end
end

@testset "no allocation in assembled functions" begin
    for p in problems()
        ocp = build_quiet(problem(p).pre)
        n, m, q = state_dimension(ocp), control_dimension(ocp), variable_dimension(ocp)
        arg(d) =
            if d == 0
                nothing
            elseif d == 1
                0.5
            else
                fill(0.5, d)
            end
        x, u, v = arg(n), arg(m), arg(q)
        dx = zeros(n)
        f = dynamics(ocp)
        @inferred f(dx, 0.0, x, u, v)
        @test allocs(f, dx, 0.0, x, u, v) == 0
        pb = path_constraints_nl(ocp)
        r = zeros(dimension(pb))
        @inferred pb.f!(r, 0.0, x, u, v)
        @test allocs(pb.f!, r, 0.0, x, u, v) == 0
    end
end

# from the review of pull request #5
@testset "unknown kinds refused, declarations read as copies" begin
    ocp = build_quiet(problem(:goddard).pre)
    @test_throws IncorrectArgument constraint_block(ocp, :paths)
    @test_throws IncorrectArgument dim_constraints(ocp, :mixed)
    d = constraint(ocp, :v_box)
    d.ub[1] = 5.0
    @test constraint(ocp, :v_box).ub == [0.1]
    pre = PreModel(ocp)
    pre.constraints[:v_box].ub[1] = 7.0
    @test constraint(ocp, :v_box).ub == [0.1]
    @test build_quiet(PreModel(ocp)) == ocp
end

@testset "review v0.1.0: dim getters and Stacked" begin
    ocp = build_quiet(problem(:double_integrator_energy).pre)
    @test !has_constraints(ocp, :path)
    getblk(ocp) = path_constraints_nl(ocp)
    getdim(ocp) = dim_constraints(ocp, :path)
    getdimbox(ocp) = dim_state_constraints_box(ocp)
    @test @inferred(getdim(ocp)) == 0
    @test @inferred(getdimbox(ocp)) == 0
    @test @inferred(getblk(ocp)) isa NonlinearBlock
    @test allocs(getdim, ocp) == 0
    @test allocs(getdimbox, ocp) == 0
    @test_throws IncorrectArgument dim_constraints(ocp, :mixed)
    # Stacked beyond 32 pieces: unrolled, no allocation
    N = 40
    fs = Tuple((v, t, x) -> (v[1]=k * x; nothing) for k in 1:N)
    S = OptimalControlModels.Dynamics.Stacked(Tuple(k:k for k in 1:N), fs)
    buf = zeros(N)
    S(buf, 0.0, 2.0)
    @test buf == 2.0 .* (1:N)
    @test allocs(S, buf, 0.0, 2.0) == 0
    @test_throws IncorrectArgument OptimalControlModels.Dynamics.Stacked(
        (1:1, 2:2), (identity,)
    )
end

@testset "a constraint read by its label: every block, merged boxes, inferred" begin
    ocp = build_quiet(problem(:goddard).pre)
    for l in constraint_labels(ocp)
        kind, r = @inferred constraint_rows(ocp, l)
        b = constraint_block(ocp, kind)
        @test kind === OCM.kind_symbol(constraint(ocp, l).kind)
        @test r == (b isa BoxBlock ? component_indices(b)[rows(b, l)] : rows(b, l))
        lb, ub = @inferred constraint_bounds(ocp, l)
        @test lb == lower_bounds(b)[rows(b, l)] && ub == upper_bounds(b)[rows(b, l)]
    end
    # two labels on the same row, and a range that is not sorted
    pre = PreModel()
    time!(pre; t0=0, tf=1)
    state!(pre, 3)
    dynamics!(pre, (dx, t, x, u, v) -> (dx.=0; nothing))
    objective!(pre, :min; mayer=(x0, xf, v) -> xf[1])
    time_dependence!(pre; autonomous=true)
    constraint!(pre, :boundary; f=(r, x0, xf, v) -> (r[1]=x0[1]; nothing), lb=0, label=:b)
    constraint!(pre, :state; rg=3:-1:2, lb=[3, 2], ub=[30, 20], label=:down)
    constraint!(pre, :state; rg=2, lb=5, ub=50, label=:two)
    ocp = build(pre; warn=false)
    @test constraint_rows(ocp, :down) == (:state, [3, 2])
    @test constraint_bounds(ocp, :down) == ([3, 5], [30, 20])
    @test constraint_rows(ocp, :two) == (:state, [2])
    @test constraint_bounds(ocp, :two) == ([5], [20])
    @test constraint_rows(ocp, :b) == (:boundary, [1])
    # an unknown label, also in a model without constraint
    foreach(l -> remove_constraint!(pre, l), [:b, :down, :two])
    for m in (ocp, build(pre)),
        (f, context) in (
            (constraint_rows, "constraint_rows"),
            (constraint_bounds, "constraint_bounds"),
            (constraint, "constraint"),
        )

        e = try
            f(m, :nope)
        catch err
            err
        end
        @test e isa PreconditionError && e.context == context
        @test e.msg == "no constraint labelled :nope"
        @test e.suggestion == "see constraint_labels"
    end
end
