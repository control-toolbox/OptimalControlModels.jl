# Abstract syntax: records of the statements, display, `@update` and `@update!`.
module TestUpdate

using Test
using OptimalControlModels
using OptimalControlModels:
    statements, StatementDefinition, EmptyDefinition, is_declared, map_functions

plain(x) = sprint(show, MIME"text/plain"(), x)
items(x) = map(r -> r.item, statements(x))
thrown(f) =
    try
        f()
        nothing
    catch e
        e
    end
function dyn(ocp, t, x, u, v)
    r = zeros(state_dimension(ocp))
    dynamics(ocp)(r, t, x, u, v)
    return r
end

base() = @def begin
    tf ∈ R, variable
    t ∈ [0, tf], time
    x = (q, v) ∈ R², state
    u ∈ R, control
    e = u(t)^2
    -1 ≤ u(t) ≤ 1, u_box
    x(0) == [-1, 0], start
    x(tf) == [0, 0]
    v(t)^2 + e ≤ 4
    ẋ(t) == [v(t), u(t)]
    tf + ∫(e) → min
end

@testset "records" begin
    ocp = base()
    @test definition(ocp) isa StatementDefinition && has_abstract_definition(ocp)
    @test items(ocp) == [
        (:variable,),
        (:time,),
        (:state,),
        (:control,),
        (:constraint, :u_box),
        (:constraint, :start),
        (:constraint, :boundary_1),
        (:constraint, :path_1),
        (:dynamics,),
        (:objective,),
    ]
    r = statements(ocp)[8]
    @test r.source == :(v(t)^2 + e ≤ 4) && r.expanded == :(v(t)^2 + u(t)^2 ≤ 4)
    @test occursin("test_update.jl", string(r.line.file))
    # nothing mutable is shared
    r.expanded.args[1] = :boom
    @test statements(ocp)[8].expanded == :(v(t)^2 + u(t)^2 ≤ 4)
    r = statements(ocp)[5]
    r.made.ub[1] = 9
    empty!(r.names)
    @test length(statements(PreModel(ocp))) == 10
    # `definition!` follows the getter
    pre = PreModel()
    @update! pre x ∈ R², state
    state!(pre, 3, "y"; replace=true)
    @test !is_declared(pre, :definition)
    @test isnothing(definition!(pre, :(a; b)))
    # reopened and built again: the same model
    @test build(PreModel(ocp)) == ocp
    @test hash(build(PreModel(ocp))) == hash(ocp)
    # the block given back defines the same problem
    again = Core.eval(@__MODULE__, :(@def $(expression(ocp))))
    @test definition(again) == definition(ocp)
    @test plain(again) == plain(ocp)
    # none for the functional API
    pre = PreModel()
    @test isempty(statements(pre)) && definition(pre) isa EmptyDefinition
end

@testset "display" begin
    s = plain(base())
    for l in (
        "objective  minimise tf + ∫ u(t)^2 dt",
        "dynamics   dx/dt = [v(t), u(t)]",
        ":start       x(0) = [-1.0, 0.0]",
        ":path_1  v(t)^2 + u(t)^2 ≤ 4.0",
    )
        @test occursin(l, s)
    end
    @test !occursin("definition", s)
    @test occursin("path, v(t)^2 + u(t)^2 ≤ 4.0", plain(PreModel(base())))
end

@testset "obsolete records" begin
    f!(r, t, x, u, v) = (r[1]=x[2]; r[2]=u; nothing)
    edits = [
        (:dynamics,) => pre -> dynamics!(pre, f!; replace=true),
        (:constraint, :u_box) => pre -> update_constraint!(pre, :u_box; ub=3),
        (:constraint, :path_1) => pre -> update_constraint!(pre, :path_1; ub=3),
        (:constraint, :start) => pre -> remove_constraint!(pre, :start),
        (:objective,) => pre -> objective!(pre, :max; mayer=(a, b, v) -> v, replace=true),
    ]
    for (item, edit) in edits
        pre = PreModel(base())
        edit(pre)
        @test setdiff(items(base()), items(pre)) == [item]
        @test items(build(pre)) == items(pre)
    end
    # names that changed, and times: the statements that use them
    pre = PreModel(base())
    control!(pre, 1, "w"; replace=true)
    @test setdiff(items(base()), items(pre)) == [
        (:control,),
        (:constraint, :u_box),
        (:constraint, :path_1),
        (:dynamics,),
        (:objective,),
    ]
    @test occursin("dx/dt = f(t, x(t), w(t), tf)", plain(pre))
    pre = PreModel(base())
    time!(pre; t0=1, indf=1, replace=true)
    @test setdiff(items(base()), items(pre)) ==
        [(:time,), (:constraint, :start), (:constraint, :boundary_1)]
    # every function replaced
    ocp = map_functions(f -> ((args...) -> f(args...)), base())
    @test items(ocp) ==
        [(:variable,), (:time,), (:state,), (:control,), (:constraint, :u_box)]
end

@testset "@update" begin
    ocp = base()
    before = plain(ocp)
    new = @update ocp begin
        u(t) ≤ 2, u_box, replace
        start, remove
        v(t) ≤ 4, path_1, replace           # another kind
        q(t) + v(t) ≤ 1
        x(tf) == [1, 1], boundary_1, replace
    end
    @test new isa Model && plain(ocp) == before
    @test constraint_labels(new) == [:u_box, :boundary_1, :path_1, :path_2]
    @test constraint_bounds(new, :u_box) == ([-Inf], [2])
    @test constraint_bounds(new, :boundary_1) == ([1, 1], [1, 1])
    @test constraint_kinds(new) == (:control, :boundary, :state, :path)
    @test dyn(new, 0.0, [1.0, 2.0], 3.0, 4.0) == [2, 3]
    # the same model written at once
    at_once = @def begin
        tf ∈ R, variable
        t ∈ [0, tf], time
        x = (q, v) ∈ R², state
        u ∈ R, control
        u(t) ≤ 2, u_box
        x(tf) == [1, 1], boundary_1
        v(t) ≤ 4, path_1
        q(t) + v(t) ≤ 1, path_2
        ẋ(t) == [v(t), u(t)]
        tf + ∫(u(t)^2) → min
    end
    @test plain(new) == plain(at_once)
    again = Core.eval(@__MODULE__, :(@def $(expression(new))))
    @test plain(again) == plain(new)
    # one statement, with marks, without a block
    @test constraint_bounds((@update ocp u(t) ≤ 5, u_box, replace), :u_box)[2] == [5]
    @test !(:start in constraint_labels(@update ocp start, remove))
    # the dynamics, by rows, then at once
    new = @update ocp begin
        ∂(q)(t) == 2v(t), replace
        ∂(v)(t) == 2u(t)
    end
    @test dyn(new, 0.0, [1.0, 2.0], 3.0, 4.0) == [4, 6]
    @test occursin("dq/dt = 2 * v(t)", plain(new)) || occursin("dq/dt = 2v(t)", plain(new))
    new = @update new ẋ(t) == [0, 0], replace
    @test dyn(new, 0.0, [1.0, 2.0], 3.0, 4.0) == [0, 0]
    # a declaration: the functions are those of the new dimension
    new = @update ocp begin
        x = (q, v, w) ∈ R³, state, replace
        ẋ(t) == [v(t), w(t), u(t)], replace
        x(0) == [0, 0, 0], start, replace
        x(tf) == [1, 1, 1], boundary_1, replace
    end
    @test state_dimension(new) == 3 &&
        isempty(OptimalControlModels.TestKit.check_conventions(new))
end

@testset "@update: names and values of the user" begin
    ocp = base()
    u, bound = 3, 7
    new = @update ocp u(t) ≤ $u + bound, u_box, replace
    @test constraint_bounds(new, :u_box)[2] == [10]
    f(o) = @update o v(t) ≤ bound, v_max
    @test constraint_bounds(f(ocp), :v_max)[2] == [7]
end

@testset "@update!: a problem in several steps" begin
    pre = PreModel()
    @test isnothing(@update! pre begin
        t ∈ [0, 1], time
        x ∈ R², state
        u ∈ R, control
    end)
    @test isnothing(time_dependence(pre))
    @update! pre ẋ(t) == [x₂(t), u(t)]
    @update! pre ∫(u(t)^2) → min
    @update! pre x(0) == [0, 0], start
    ocp = build(pre)
    @test is_autonomous(ocp) && constraint_labels(ocp) == [:start]
    @update! pre u, remove
    @test isnothing(control(pre))
    # all or nothing
    pre = PreModel(ocp)
    before = plain(pre)
    e = thrown() do
        @update! pre begin
            start, remove
            x₁(t) ≤ 1
            x₁(0.5) ≤ 1
        end
    end
    @test e isa ParsingError && plain(pre) == before && build(pre) == ocp
end

@testset "time dependence" begin
    ocp = base()
    timed = @update ocp t * u(t) ≤ 1, c
    @test is_autonomous(ocp) && !is_autonomous(timed)
    @test is_autonomous(@update timed c, remove)            # every formula is known
    # a function of the functional API: autonomous only if declared so
    pre = PreModel(ocp)
    dynamics!(pre, (r, t, x, u, v) -> (r.=t; nothing); replace=true)
    time_dependence!(pre; autonomous=false, replace=true)
    @update! pre q(t) + v(t) ≤ 1
    @test !is_autonomous(build(pre))
    time_dependence!(pre; autonomous=true, replace=true)
    @update! pre q(t) - v(t) ≤ 1
    @test is_autonomous(build(pre))
    @update! pre q(t) - t ≤ 1
    @test !is_autonomous(build(pre))
end

@testset "time dependence: inferred, not stored" begin
    pre = PreModel()
    @update! pre begin
        t ∈ [0, 1], time
        x ∈ R², state
        u ∈ R, control
        ∫(u(t)^2) → min
    end
    @test time_dependence(pre) == Autonomous() && !is_declared(pre, :time_dependence)
    dynamics!(pre, (r, t, x, u, v) -> (r.=t; nothing))
    @test isnothing(time_dependence(pre))
    @test_throws InconsistentModel build(pre)
    time_dependence!(pre; autonomous=false)
    @test !is_autonomous(build(pre))
    # a statement with the time, replaced in the same block
    ocp = @def begin
        t ∈ [0, 1], time
        x ∈ R², state
        u ∈ R, control
        ∂(x₁)(t) == t
        ẋ(t) == [x₂(t), u(t)], replace
        ∫(u(t)^2) → min
    end
    @test is_autonomous(ocp) && (:dynamics,) in items(ocp)
end

@testset "expression: aliases" begin
    ocp = @def begin
        T1 = 2
        m = 2
        t ∈ [0, T1], time
        x = (a, b) ∈ R^m, state
        u ∈ R, control
        w = x₂
        ∂(a)(t) == w(t)
        ẇ(t) == u(t)
        x(0) == [0, 0]
        0 ≤ (a(t) > 0 ? b(t) : u(t)) ≤ 1, d
        ∫(u(t)^2) → min
    end
    e = expression(ocp)
    @test :(∂(x₂)(t) == u(t)) in e.args
    again = Core.eval(@__MODULE__, :(@def $e))
    @test plain(again) == plain(ocp) && definition(again) == definition(ocp)
    # on one line
    @test occursin(":d  0.0 ≤ (a(t) > 0 ? b(t) : u(t)) ≤ 1.0", plain(ocp))
end

@testset "both styles" begin
    pre = PreModel()
    time!(pre; t0=0, tf=1, time_name=:s)
    state!(pre, 2, "y", ["a", "b"])
    @update! pre begin
        ẏ(s) == [b(s), 0]
        a(1) → max
    end
    constraint!(pre, :boundary; f=(r, x0, xf, v) -> (r[1]=x0[1]; nothing), lb=0, ub=0)
    # the function given by hand may depend on the time
    @test isnothing(time_dependence(pre))
    @test_throws InconsistentModel build(pre)
    time_dependence!(pre; autonomous=true)
    ocp = build(pre)
    @test items(ocp) == [(:dynamics,), (:objective,)]
    s = plain(ocp)
    @test occursin("dy/ds = [b(s), 0]", s) && occursin("maximise a(1)", s)
    @test occursin("b(y(t0), y(tf)) = 0.0", s)
    # an expression given by hand no longer holds after an update
    pre = PreModel(ocp)
    definition!(pre, :(a; b); replace=true)
    @update! pre a(s) ≤ 1
    @test items(pre) == [(:constraint, :state_1)]
    definition!(pre, :(a; b); replace=true)
    @update! pre state_1, remove
    @test definition(pre) isa EmptyDefinition
end

@testset "errors" begin
    ocp = base()
    cases = [
        PreconditionError => () -> (@update ocp ẋ(t) == [0, 0]),
        PreconditionError => () -> (@update ocp u(t) ≤ 1, u_box),
        PreconditionError => () -> (@update ocp u(t) ≤ 1, nolabel, replace),
        PreconditionError => () -> (@update ocp nolabel, remove),
        ParsingError => () -> (@update ocp u(t) ≤ 1, replace),
        ParsingError => () -> (@update ocp x, remove),
        ParsingError => () -> (@update ocp q, remove),
        ParsingError => () -> (@update ocp u(t) ≤ 1, remove, a),
        InconsistentModel => () -> (@update ocp u, remove),     # its box is still there
        IncorrectArgument => () -> (@update PreModel(ocp) start, remove),
        IncorrectArgument => () -> (@update! ocp start, remove),
        IncorrectArgument => () -> (@update 1 start, remove),
        IncorrectArgument => () -> (@update! 1 start, remove),
    ]
    for (T, f) in cases
        @test thrown(f) isa T
    end
    # a label that is also a name
    pre = PreModel(ocp)
    constraint!(pre, :control; ub=3, label=:u)
    @test occursin(
        "both a label and a name", thrown(() -> (@update! pre u, remove)).issues[1].reason
    )
end

end # module
