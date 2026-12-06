# Ported from CTModels v0.21.4, test/suite/building. The name of a test set is the name of the
# CTModels file it comes from.

@testset "test_state, test_control, test_variable" begin
    cases = ((state!, state, "x"), (control!, control, "u"), (variable!, variable, "v"))
    for (set!, get, default) in cases
        pre = PreModel()
        @test isnothing(get(pre))
        set!(pre, 1)
        @test !isnothing(get(pre))
        @test_throws PreconditionError set!(pre, 1)
        # names: default, string, symbol, components as strings or symbols
        for (args, nm, comps) in (
            ((1,), default, [default]),
            ((1, "y"), "y", ["y"]),
            ((2,), default, default .* ["₁", "₂"]),
            ((2, :y), "y", ["y₁", "y₂"]),
            ((2, "y", ["a", "b"]), "y", ["a", "b"]),
            ((2, "y", [:a, :b]), "y", ["a", "b"]),
            ((1, "y", ["y"]), "y", ["y"]),
        )
            pre = PreModel()
            set!(pre, args...)
            a = get(pre)
            @test dimension(a) == args[1]
            @test name(a) == nm
            @test collect(components(a)) == comps
            @test (@inferred name(a)) isa String
            @test (@inferred dimension(a)) isa Int
            @inferred components(a)
        end
        # wrong number of names, empty names, names used twice
        for args in (
            (2, "y", ["a"]),
            (1, ""),
            (2, "y", ["", "a"]),
            (2, "y", ["y", "a"]),
            (2, "y", ["a", "a"]),
        )
            @test_throws IncorrectArgument set!(PreModel(), args...)
        end
        # names taken by another part of the problem
        others = Any[(pre, nm) -> time!(pre; t0=0, tf=1, time_name=nm)]
        for (other!, _, _) in cases
            other! === set! || push!(others, (pre, nm) -> other!(pre, 1, nm))
            other! === set! || push!(others, (pre, nm) -> other!(pre, 2, "z", [nm, "zz"]))
        end
        for other! in others, args in ((1, "c"), (2, "y", ["c", "d"]))
            pre = PreModel()
            other!(pre, "c")
            @test_throws IncorrectArgument set!(pre, args...)
        end
    end
    @test_throws IncorrectArgument state!(PreModel(), 0)
    @test_throws IncorrectArgument control!(PreModel(), 0)
end

@testset "dimensions of a pre-model" begin
    dims(pre) = (state_dimension(pre), control_dimension(pre), variable_dimension(pre))
    @test dims(PreModel()) == (nothing, 0, 0)
    @test dims(ct_pre(; n=3, m=2, q=1)) == (3, 2, 1)
end

@testset "test_times" begin
    pre = PreModel()
    @test isnothing(times(pre))
    time!(pre; t0=0.0, tf=10.0, time_name="s")
    @test time_name(pre) == "s"
    @test_throws PreconditionError time!(pre; t0=0.0, tf=10.0)

    values_at(pre, v) = map(p -> Times.time_value(p, v), time_points(pre))
    for (q, kw, v, expected) in (
        (0, (t0=0.0, tf=10.0), nothing, (0.0, 10.0)),
        (1, (ind0=1, tf=10.0), [0.0], (0.0, 10.0)),
        (2, (ind0=2, tf=10.0), [0.0, 1.0], (1.0, 10.0)),
        (1, (t0=0.0, indf=1), [10.0], (0.0, 10.0)),
        (2, (t0=0.0, indf=2), [0.0, 1.0], (0.0, 1.0)),
        (2, (ind0=1, indf=2), [0.0, 1.0], (0.0, 1.0)),
    )
        pre = PreModel()
        q > 0 && variable!(pre, q)
        time!(pre; kw...)
        @test values_at(pre, v) == expected
    end

    for kw in ((ind0=1, tf=10.0), (t0=0.0, indf=1), (ind0=1, indf=2))
        @test_throws PreconditionError time!(PreModel(); kw...)
    end
    for kw in (
        (ind0=0, tf=10.0),
        (ind0=3, tf=10.0),
        (t0=0.0, indf=0),
        (t0=0.0, indf=3),
        (ind0=0, indf=3),
        (ind0=3, indf=3),
        (t0=0.0, ind0=1),
        (tf=10.0, indf=1),
        (t0=0.0, tf=10.0, indf=1),
        (t0=1.0, tf=0.0),
        (t0=1.0, tf=1.0),
        (t0=0, tf=1, time_name=""),
        (t0=0, tf=1, time_name="v"),
        (t0=0, tf=1, time_name="v₁"),
    )
        pre = PreModel()
        variable!(pre, 2)
        @test_throws IncorrectArgument time!(pre; kw...)
        @test isnothing(times(pre))
    end
    for set! in (state!, control!)
        pre = PreModel()
        set!(pre, 1, "c")
        @test_throws IncorrectArgument time!(pre; t0=0, tf=1, time_name="c")
    end

    # time points on their own
    p = Times.FixedTime("s", 1.0)
    @test Times.time_value(p, nothing) == 1.0
    @test name(p) == "s"
    p = Times.FreeTime("s", 2)
    @test Times.time_index(p) == 2
    @test name(p) == "s"
    @test Times.time_value(p, view([0.0, 1.0, 3.0], 2:3)) == 3.0   # any abstract vector
    @test_throws IncorrectArgument Times.time_value(p, [1.0])
    @test_throws IncorrectArgument Times.time_value(p, Float64[])
    reg = Times.TimeRegistry(Times.FixedTime("t0", 0.0), Times.FreeTime("tf", 1))
    @test Times.is_fixed(Times.initial_point(reg)) &&
        !Times.is_free(Times.initial_point(reg))
    @test Times.is_free(Times.final_point(reg)) && !Times.is_fixed(Times.final_point(reg))
end

@testset "test_time_dependence" begin
    pre = PreModel()
    @test isnothing(time_dependence(pre))
    time_dependence!(pre; autonomous=true)
    @test time_dependence(pre) === Autonomous()
    @test_throws PreconditionError time_dependence!(pre; autonomous=false)
    @test time_dependence(ct_pre(; autonomous=false)) === NonAutonomous()
end

@testset "test_dynamics" begin
    full!(r, t, x, u, v) = (r[1]=t + x[1]; r[2]=u + x[2]; r[3]=v + x[3]; nothing)
    p1!(r, t, x, u, v) = (r[1]=t + x[1]; nothing)
    p2!(r, t, x, u, v) = (r[1]=u + x[2]; nothing)
    p3!(r, t, x, u, v) = (r[1]=v + x[3]; nothing)
    p12!(r, t, x, u, v) = (r[1]=t + x[1]; r[2]=u + x[2]; nothing)
    p23!(r, t, x, u, v) = (r[1]=u + x[2]; r[2]=v + x[3]; nothing)
    args = (10.0, [20.0, 21.0, 22.0], 100.0, 1000.0)
    expected = zeros(3)
    full!(expected, args...)
    new() = ct_pre(; n=3, m=1, q=1, dynamics=nothing)
    for pieces in (
        [full!],
        [1:1 => p1!, 2:2 => p2!, 3:3 => p3!],
        [3 => p3!, 1 => p1!, 2 => p2!],
        [1:2 => p12!, 3:3 => p3!],
        [2:3 => p23!, 1:1 => p1!],
        [1:3 => full!],
    )
        pre = new()
        for p in pieces
            p isa Pair ? dynamics!(pre, p...) : dynamics!(pre, p)
        end
        ocp = build(pre)
        @test length(dynamics_parts(ocp)) == length(pieces)
        r = zeros(3)
        @inferred dynamics(ocp)(r, args...)
        @test r == expected
        r = zeros(3)
        for (rg, f!) in dynamics_parts(ocp)
            f!(view(r, rg), args...)
        end
        @test r == expected
    end

    # full and partial definitions do not mix
    pre = new()
    dynamics!(pre, full!)
    @test_throws PreconditionError dynamics!(pre, full!)
    @test_throws PreconditionError dynamics!(pre, 1:1, p1!)
    pre = new()
    dynamics!(pre, 1:1, p1!)
    @test_throws PreconditionError dynamics!(pre, full!)
    # rows outside the state; overlaps (CTModels: PreconditionError)
    for rg in (0:0, -1:-1, 4:4, 3:4, 0, 4)
        @test_throws IncorrectArgument dynamics!(new(), rg, p1!)
    end
    for (a, b) in ((2:2, 1:2), (1:2, 2:3))
        pre = new()
        dynamics!(pre, a, p1!)
        @test_throws IncorrectArgument dynamics!(pre, b, p1!)
    end
    # a piece needs the state; rows left undefined are reported by build
    @test_throws PreconditionError dynamics!(PreModel(), 1:1, p1!)
    pre = new()
    dynamics!(pre, 1:2, p12!)
    @test_throws InconsistentModel build(pre)
end

@testset "test_objective" begin
    g(x0, xf, v) = x0 + xf + v
    f0(t, x, u, v) = t + x + u + v
    for (args, kw, crit) in (
        ((:min,), (mayer=g,), :min),
        ((:max,), (lagrange=f0,), :max),
        ((), (mayer=g, lagrange=f0), :min),          # the default criterion is :min
    )
        pre = ct_pre(; n=1, m=1, q=1, objective=false)
        objective!(pre, args...; kw...)
        @test criterion(objective(pre)) == crit
        @test_throws PreconditionError objective!(pre, args...; kw...)
        ocp = build(pre)
        @test criterion(ocp) == crit
        @test has_mayer_cost(ocp) == haskey(kw, :mayer)
        @test has_lagrange_cost(ocp) == haskey(kw, :lagrange)
        if has_mayer_cost(ocp)
            @test mayer(ocp) === g
        else
            @test_throws PreconditionError mayer(ocp)
        end
        if has_lagrange_cost(ocp)
            @test lagrange(ocp) === f0
        else
            @test_throws PreconditionError lagrange(ocp)
        end
    end
    for (crit, stored) in ((:min, :min), (:max, :max), (:MIN, :min), (:MAX, :max))
        pre = PreModel()
        objective!(pre, crit; mayer=g)
        @test criterion(objective(pre)) === stored
        objective!(pre, crit, OCM.LagrangeTerm(f0); replace=true)
        @test criterion(objective(pre)) === stored
    end
    @test_throws IncorrectArgument objective!(PreModel(), :min)
    for crit in (:invalid, :optimize, :Minimize)
        @test_throws IncorrectArgument objective!(PreModel(), crit; mayer=g)
    end
end

@testset "test_constraints: declarations" begin
    new() = ct_pre(; n=2, m=1, q=1)
    f!(r, args...) = (r.=0; nothing)
    # what must be declared first
    @test_throws PreconditionError constraint!(PreModel(), :state; lb=[0], ub=[1])
    @test_throws PreconditionError constraint!(ct_pre(; m=0), :control; rg=1, lb=-1, ub=1)
    @test_throws PreconditionError constraint!(ct_pre(; q=0), :variable; lb=0)
    # labels are unique, over all kinds
    pre = new()
    constraint!(pre, :state; lb=[0, 1], label=:cons)
    @test_throws PreconditionError constraint!(pre, :control; lb=0, label=:cons)
    @test_throws PreconditionError constraint!(pre, :state; lb=[0, 1], label=:cons)
    # wrong arguments (no bound at all: PreconditionError in CTModels)
    for (kind, kw) in (
        (:state, (;)),
        (:state, (lb=[0, 1], ub=[0, 1, 2])),
        (:state, (lb=[0, 1], ub=[2])),
        (:boundary, (f=f!, lb=[0, 0, 1], ub=[0, 1, 2], codim_f=2)),
        (:boundary, (lb=[0, 0], ub=[0, 1])),
        (
            (k, (; b => [0, 1, 2])) for k in (:state, :control, :variable) for
            b in (:lb, :ub)
        )...,
        (:dummy, (lb=[0], ub=[1])),
        (:dummy, (rg=1:2, lb=[0, 1], ub=[1, 2])),
        (:dummy, (f=f!, lb=[0, 1], ub=[1, 2])),
        (:state, (rg=1:2, lb=[0], ub=[1])),
        (:state, (rg=3:4, lb=[0, 1], ub=[1, 2])),
        (:control, (rg=2:3, lb=[0, 1], ub=[1, 2])),
        (:variable, (rg=2:3, lb=[0, 1], ub=[1, 2])),
        (:variable, (f=f!, rg=1:2, lb=[0, 1], ub=[1, 2])),
        # lb > ub
        (:state, (lb=[1.0, 2.0], ub=[0.5, 1.0])),
        (:control, (lb=[2.0], ub=[1.0])),
        (:variable, (lb=[1.5], ub=[0.5])),
        (:boundary, (f=f!, lb=[1.0, 2.0], ub=[0.5, 1.0])),
        (:path, (f=f!, lb=[2.0], ub=[1.0])),
    )
        pre = new()
        @test_throws IncorrectArgument constraint!(pre, kind; kw...)
        @test isempty(constraint_labels(pre))
    end
    # what is stored
    pre = new()
    for (kind, kw) in (
        (:path, (f=f!, lb=[0, 1], ub=[1, 2])),
        (:boundary, (f=f!, lb=[0, 1], ub=[1, 2])),
        (:state, (rg=1:2, lb=[0, 1], ub=[1, 2])),
        (:control, (rg=1:1, lb=[1], ub=[1])),
        (:variable, (rg=1:1, lb=[1], ub=[1])),
    )
        constraint!(pre, kind; kw..., label=kind)
        d = constraint(pre, kind)
        @test OCM.kind_symbol(OCM.declaration_kind(d)) === kind
        @test OCM.declaration_keywords(d) == kw
    end
    # a component without a finite bound, an equality, a thin box
    pre = ct_pre(; n=3, m=2, q=1)
    constraint!(pre, :control; lb=[-1.0, -Inf], ub=[1.0, Inf])
    constraint!(pre, :variable; lb=[0.5], ub=[0.5])
    constraint!(pre, :state; lb=zeros(3), ub=fill(1e-10, 3))
    ocp = build(pre)
    @test upper_bounds(control_constraints_box(ocp)) == [1.0, Inf]
    @test lower_bounds(variable_constraints_box(ocp)) == [0.5]
    @test dim_state_constraints_box(ocp) == 3
end

@testset "test_constraints, test_dedup: boxes" begin
    dims = (state=3, control=3, variable=3)
    for (kind, box) in (
        (:state, state_constraints_box),
        (:control, control_constraints_box),
        (:variable, variable_constraints_box),
    )
        # declarations (label, rg, lb, ub), then the block: components, bounds, labels
        for (decls, idx, lb, ub, labels) in (
            ([], Int[], Float64[], Float64[], Vector{Symbol}[]),
            (
                [(:s, 1:3, [0, 1, 2], [1, 2, 3])],
                [1, 2, 3],
                [0, 1, 2],
                [1, 2, 3],
                [[:s], [:s], [:s]],
            ),
            ([(:s, 2:3, [0, 1], [1, 2])], [2, 3], [0, 1], [1, 2], [[:s], [:s]]),
            ([(:a, 1, 0, 2), (:b, 1, 0.5, 1.5)], [1], [0.5], [1.5], [[:a, :b]]),
            (
                [(:a, 1:2, [0, 1], [1, 2]), (:b, 2:3, [0.5, 1.5], [1.5, 2.5])],
                [1, 2, 3],
                [0, 1, 1.5],
                [1, 1.5, 2.5],
                [[:a], [:a, :b], [:b]],
            ),
            ([(:c3, 3, 0, 4), (:c1, 1, -1, 2)], [1, 3], [-1, 0], [2, 4], [[:c1], [:c3]]),
            (
                [(:a, 1, -1, 1), (:b, 2, 0, 1), (:c, 2, 0.5, 2)],
                [1, 2],
                [-1, 0.5],
                [1, 1],
                [[:a], [:b, :c]],
            ),
        )
            pre = ct_pre(; n=dims.state, m=dims.control, q=dims.variable)
            for (l, rg, lo, hi) in decls
                constraint!(pre, kind; rg=rg, lb=lo, ub=hi, label=l)
            end
            merged = count(ls -> length(ls) > 1, labels)
            ocp = @test_logs fill(
                (:warn, r"box constraints merged on component"), merged
            )... build(pre)
            b = box(ocp)
            @test component_indices(b) == idx
            @test lower_bounds(b) == lb
            @test upper_bounds(b) == ub
            @test row_labels(b) == labels
            @test dim_constraints(ocp, kind) == length(idx)
        end
        # empty intersection (CTModels: IncorrectArgument)
        pre = ct_pre(; n=dims.state, m=dims.control, q=dims.variable)
        constraint!(pre, kind; rg=1, lb=5, ub=10, label=:a)
        constraint!(pre, kind; rg=1, lb=0, ub=3, label=:b)
        @test_throws InconsistentModel build(pre)
    end
end

@testset "test_constraints: nonlinear blocks" begin
    path1!(r, t, x, u, v) = (r[1]=x[1] + u; nothing)
    path2!(r, t, x, u, v) = (r[1]=x[2]; r[2]=t; nothing)
    boundary1!(r, x0, xf, v) = (r[1]=x0[1]; nothing)
    boundary2!(r, x0, xf, v) = (r[1]=xf[1]; nothing)
    val(b, args...) = (r=zeros(dimension(b)); block_function(b)(r, args...); r)
    path = (0.5, [3.0, 4.0], 7.0, nothing)
    boundary = ([2.0, 0.0], [5.0, 0.0], nothing)

    ocp = build(ct_pre())
    @test val(path_constraints_nl(ocp), path...) == []
    @test val(boundary_constraints_nl(ocp), boundary...) == []

    pre = ct_pre()
    constraint!(pre, :path; f=path2!, lb=[0, 0], ub=[1, 1])
    constraint!(pre, :boundary; f=boundary1!, lb=0, ub=1)
    ocp = build(pre)
    @test val(path_constraints_nl(ocp), path...) == [4.0, 0.5]
    @test val(boundary_constraints_nl(ocp), boundary...) == [2.0]

    pre = ct_pre()
    constraint!(pre, :path; f=path1!, lb=0, ub=1)
    constraint!(pre, :path; f=path2!, lb=[0, 0], ub=[1, 1])
    constraint!(pre, :boundary; f=boundary1!, lb=0, ub=1)
    constraint!(pre, :boundary; f=boundary2!, lb=0, ub=1)
    ocp = build(pre)
    @test val(path_constraints_nl(ocp), path...) == [10.0, 4.0, 0.5]
    @test val(boundary_constraints_nl(ocp), boundary...) == [2.0, 5.0]
end

@testset "test_definition" begin
    ex = :(x = 1)
    d = OCM.ExpressionDefinition(ex)
    @test d isa OCM.AbstractDefinition && OCM.EmptyDefinition() isa OCM.AbstractDefinition
    @test d.expr == ex
    pre = PreModel()
    @test definition(pre) isa OCM.EmptyDefinition
    definition!(pre, OCM.EmptyDefinition())
    @test definition(pre) isa OCM.EmptyDefinition
    for x in (ex, d)                                # an expression, or a definition
        pre = ct_pre()
        definition!(pre, x)
        @test definition(pre) == d
        ocp = build(pre)
        @test has_abstract_definition(ocp)
        @test definition(ocp).expr == ex
    end
    for p in (pre, build(pre), definition(pre))
        @test expression(p) == ex
        push!(expression(p).args, 1)               # a copy
        @test expression(p) == ex
    end
    ocp = build(ct_pre())
    @test !has_abstract_definition(ocp)
    @test definition(ocp) isa OCM.EmptyDefinition
    # an array interpolated in the expression is copied too
    pre = ct_pre()
    definition!(pre, :(y == $([1.0 2.0]) * x))
    ocp = build(pre)
    expression(ocp).args[3].args[2][1] = 99
    @test expression(ocp).args[3].args[2] == [1.0 2.0]
end

@testset "test_defaults" begin
    for (nm, k) in (("x", 1), ("x", 3), ("u", 1), ("u", 12))
        c = OCM.default_components(nm, k)
        @test length(c) == k && allunique(c) && all(startswith(nm), c)
    end
    @test OCM.default_components("x", 12)[[1, 10, 12]] == ["x₁", "x₁₀", "x₁₂"]
    pre = ct_pre()
    constraint!(pre, :state; rg=1, lb=0)
    constraint!(pre, :state; rg=2, lb=0)
    @test allunique(constraint_labels(pre)) && length(constraint_labels(pre)) == 2
    @test time_name(pre) == "t"
end

@testset "test_name_validation, test_name_conflicts_integration" begin
    pre = PreModel()
    used(; kw...) = first.(OCM.declared_names(pre; kw...))
    @test isempty(used())
    state!(pre, 2, "x", ["x₁", "x₂"])
    @test used() == ["x", "x₁", "x₂"]
    control!(pre, 1, "u")
    @test used() == ["x", "x₁", "x₂", "u"]
    time!(pre; t0=0, tf=1, time_name="t")
    @test used() == ["t", "x", "x₁", "x₂", "u"]
    variable!(pre, 1, "v")
    @test used() == ["t", "x", "x₁", "x₂", "u", "v"]
    @test used(; except=:state) == ["t", "u", "v"]
    @test used(; except=:control) == ["t", "x", "x₁", "x₂", "v"]
    @test used(; except=:time) == ["x", "x₁", "x₂", "u", "v"]

    # a declaration replaced gives its names back, and only its own
    state!(pre, 2, "x", ["x₂", "x₁"]; replace=true)
    @test_throws IncorrectArgument state!(pre, 2, "x", ["x₁", "u"]; replace=true)
    @test used() == ["t", "x", "x₂", "x₁", "u", "v"]   # unchanged by the call rejected

    # names in Unicode
    pre = PreModel()
    time!(pre; t0=0, tf=1, time_name="τ")
    state!(pre, 2, "ξ", ["ξ₁", "ξ₂"])
    control!(pre, 1, "μ")
    @test_throws IncorrectArgument variable!(pre, 1, "ξ₂")
    variable!(pre, 1, "λ")
    @test (time_name(pre), name(state(pre)), name(control(pre)), name(variable(pre))) ==
        ("τ", "ξ", "μ", "λ")

    # the name "v" is free without a variable, "u" without a control
    pre = PreModel()
    time!(pre; t0=0, tf=1, time_name="v")
    state!(pre, 2, "x", ["u", "w"])
    @test isnothing(control(pre)) && isnothing(variable(pre))

    # every kind of constraint in one problem
    pre = ct_pre(; n=2, m=1, q=1)
    constraint!(pre, :state; lb=[-5, -5], ub=[5, 5], label=:state_box)
    constraint!(pre, :control; lb=[-1], ub=[1], label=:control_box)
    constraint!(pre, :variable; lb=[0], ub=[10], label=:variable_box)
    path!(r, t, x, u, v) = (r[1]=x[1]^2 + u^2; nothing)
    boundary!(r, x0, xf, v) = (r[1]=x0[1]; r[2]=xf[1]; nothing)
    constraint!(pre, :path; f=path!, lb=[0], ub=[1], label=:path_c)
    constraint!(pre, :boundary; f=boundary!, lb=[0, 0], ub=[1, 1], label=:boundary_c)
    ocp = @test_logs build(pre)
    @test constraint_labels(ocp) ==
        [:state_box, :control_box, :variable_box, :path_c, :boundary_c]
end

@testset "test_building_exceptions" begin
    # every error says what is wrong and where; a repeated call says how to go on
    function caught(f)
        return try
            f()
            nothing
        catch e
            e
        end
    end
    pre = ct_pre(; n=2, m=1, q=1)
    constraint!(pre, :state; lb=[0, 0], label=:test)
    for f in (
        () -> state!(pre, 3),
        () -> control!(pre, 2),
        () -> variable!(pre, 2),
        () -> time!(pre; t0=1, tf=2),
        () -> objective!(pre, :min; mayer=(x0, xf, v) -> 0.0),
        () -> dynamics!(pre, (r, t, x, u, v) -> nothing),
        () -> constraint!(pre, :state; lb=[0, 0], label=:test),
    )
        e = caught(f)
        @test e isa PreconditionError
        @test occursin("already declared", e.reason)
        @test !isempty(e.suggestion) && !isempty(e.context)
    end
    e = caught(() -> constraint!(pre, :state; lb=[0, 1], ub=[2]))
    @test e isa IncorrectArgument
    @test occursin("lb has length 2 and ub length 1", e.reason)
    @test !isempty(e.context)
end
