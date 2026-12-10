# Type-level data: interior time points, dimensions in the argument types, block
# accessors, no shared mutable state (review findings 10, 11, 12, 19).

function tl_pre()
    pre = PreModel()
    variable!(pre, 2, "w", ["tf", "τ"])
    time!(pre; t0=0, indf=1)
    time_point!(pre, :m; t=0.5)
    time_point!(pre, "τ"; ind=2)
    state!(pre, 2)
    control!(pre, 1)
    dynamics!(pre, (dx, t, x, u, v) -> (dx[1]=x[2]; dx[2]=u; nothing))
    objective!(pre, :min; mayer=(x0, xf, v) -> v[1])
    constraint!(pre, :state; rg=2:-1:1, lb=[30, 20], label=:c)
    constraint!(
        pre, :path; f=(val, t, x, u, v) -> (val[1]=u; nothing), lb=-1, ub=1, label=:p
    )
    time_dependence!(pre; autonomous=true)
    return pre
end

# finding 10 of the independent review of v0.1.0
@testset "interior time points" begin
    ocp = build(tl_pre())
    tv(o, v) = OCM.time_value(time_point(o, :τ), v)
    @test @inferred(tv(ocp, [1.0, 0.3])) == 0.3
    tm(o) = time_point(o, :m)
    @test @inferred(tm(ocp)) == OCM.FixedTime("m", 0.5)
    @test time_points(ocp) isa Tuple && length(time_points(ocp)) == 4
    @test OCM.interior_points(times(ocp)) isa Tuple
    @test_throws PreconditionError time_point(ocp, :nope)
    # replace keeps the position; removal
    pre = tl_pre()
    time_point!(pre, :m; t=0.25, replace=true)
    @test [name(p) for p in time_points(pre)] == ["t0", "tf", "m", "τ"]
    @test time_point(pre, :m).value == 0.25
    remove_time_point!(pre, :m)
    @test [name(p) for p in time_points(pre)] == ["t0", "tf", "τ"]
    # time! with replace keeps the interior points
    time!(pre; t0=0, tf=2, replace=true)
    @test time_point(pre, "τ") == OCM.FreeTime("τ", 2)
    # round trip and hash
    ocp = build(tl_pre())
    @test build(PreModel(ocp)) == ocp && hash(build(PreModel(ocp))) == hash(ocp)
end

# finding 11 of the independent review of v0.1.0
@testset "dimensions in the types" begin
    ocp = build(tl_pre())
    @test state(ocp) isa OCM.StateArgument{2} && control(ocp) isa OCM.ControlArgument{1}
    nd(o) = (state_dimension(o), control_dimension(o), variable_dimension(o))
    @test @inferred(nd(ocp)) == (2, 1, 2)
    # the consumer of the review: scalar when the dimension is 1, built type-stably
    arg(X, d::Int) =
        if d == 0
            nothing
        elseif d == 1
            X[1]
        else
            X
        end
    function rhs!(dx, o, t, X, U, V)
        dynamics(o)(
            dx,
            t,
            arg(X, state_dimension(o)),
            arg(U, control_dimension(o)),
            arg(V, variable_dimension(o)),
        )
        return nothing
    end
    dx, X, U, V = zeros(2), [1.0, 2.0], [3.0], [1.0, 0.5]
    rhs!(dx, ocp, 0.0, X, U, V)
    @test dx == [2.0, 3.0]
    @test allocs(rhs!, dx, ocp, 0.0, X, U, V) == 0
    @test OCM.StateArgument("x", ["a", "b"]) == OCM.StateArgument{2}("x", ("a", "b"))
end

# finding 12 of the independent review of v0.1.0
@testset "block accessors" begin
    ocp = build(tl_pre())
    b = state_constraints_box(ocp)
    @test lower_bounds(b) == [20.0, 30.0] && upper_bounds(b) == [Inf, Inf]
    @test component_indices(b) == [1, 2]
    @test row_labels(b) == [[:c], [:c]]
    @test sort(rows(b, :c)) == [1, 2]
    @test_throws PreconditionError rows(b, :nope)
    p = path_constraints_nl(ocp)
    val = zeros(1)
    block_function(p)(val, 0.0, [1.0, 2.0], 0.7, [1.0, 0.5])
    @test val == [0.7] && dimension(p) == 1 && rows(p, :p) == [1]
end

# finding 19 of the independent review of v0.1.0
@testset "no shared mutable state" begin
    ocp = build(tl_pre())
    @test_throws MethodError push!(components(state(ocp)), "z")
    @test state_dimension(ocp) == 2
    sc = state_components(ocp)
    push!(sc, "z")
    @test state_components(ocp) == ["x₁", "x₂"]
    ex = :(a + b)
    pre = tl_pre()
    definition!(pre, ex)
    ocp = build(pre)
    h = hash(ocp)
    push!(ex.args, :c)
    @test hash(ocp) == h && definition(ocp).expr == :(a + b)
end

# from the review of pull request #17
@testset "definitions copied, time points checked by the registry" begin
    # definitions given as objects are copied too, and getters hand out copies
    ex = :(a + b)
    pre = tl_pre()
    definition!(pre, OCM.ExpressionDefinition(ex))
    ocp = build(pre)
    h = hash(ocp)
    push!(ex.args, :c)
    push!(definition(ocp).expr.args, :z)
    @test hash(ocp) == h && definition(ocp).expr == :(a + b)
    # the registry checks its points
    @test_throws IncorrectArgument OCM.TimeRegistry(
        OCM.FixedTime("s0", 0.0), OCM.FixedTime("tf", 1.0)
    )
    @test_throws IncorrectArgument OCM.TimeRegistry(
        OCM.FixedTime("t0", 0.0), OCM.FixedTime("tf", 1.0), (m=0.5,)
    )
    @test_throws IncorrectArgument OCM.TimeRegistry(
        OCM.FixedTime("t0", 0.0), OCM.FixedTime("tf", 1.0), (a=OCM.FixedTime("b", 0.5),)
    )
    # time! with replace checks the interior points kept
    pre = tl_pre()
    @test_throws IncorrectArgument time!(pre; t0=0, indf=2, replace=true)       # τ uses index 2
    pre = PreModel()
    time!(pre; t0=0, tf=1)
    time_point!(pre, :m; t=0.5)
    @test_throws IncorrectArgument time!(pre; t0=0, tf=0.2, replace=true)
    time!(pre; t0=0, tf=2, replace=true)
    @test time_point(pre, :m) == OCM.FixedTime("m", 0.5)
end
