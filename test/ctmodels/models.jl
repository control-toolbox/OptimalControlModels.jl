# Ported from CTModels v0.21.4, test/suite/components, models, integration and display, and the
# problems without control of test/suite/building. The name of a test set is the name of the
# CTModels file it comes from.

# What CTModels returns with `constraint(ocp, label)`: kind, indices, bounds of the model.
function ct_constraint(ocp, label)
    return (constraint_rows(ocp, label)..., constraint_bounds(ocp, label)...)
end
ct_value(ocp, label, args...) = vcat(constraint_function(ocp, label)(args...))

@testset "test_components" begin
    for (T, nm, comps) in (
        (OCM.StateArgument, "y", ["u", "v"]),
        (OCM.ControlArgument, "u", ["u₁", "u₂"]),
        (OCM.VariableArgument, "v", ["v₁", "v₂"]),
    )
        a = T(nm, comps)
        @test dimension(a) == 2
        @test name(a) == nm
        @test collect(components(a)) == comps
    end
    g(x0, xf, v) = x0[1] + xf[1]
    f0(t, x, u, v) = u[1]^2
    M, L = OCM.MayerTerm, OCM.LagrangeTerm
    for (crit, ts, has_g, has_f0) in (
        (:min, (M(g),), true, false),
        (:max, (L(f0),), false, true),
        (:min, (M(g), L(f0)), true, true),
    )
        o = OCM.ObjectiveFunction(crit, ts)
        @test criterion(o) == crit
        @test OCM.has_term(o, M) == has_g
        @test OCM.has_term(o, L) == has_f0
    end
end

struct CTArgument <: OCM.AbstractArgument
    name::String
    components::Vector{String}
end

@testset "test_contracts" begin
    # the interface of an argument holds for the arguments of OCM and for a new one
    for a in (
        CTArgument("p", ["p1", "p2"]),
        OCM.StateArgument("x", ["x1"]),
        OCM.ControlArgument("u", ["u1", "u2"]),
        OCM.VariableArgument("v", ["v1"]),
    )
        @test name(a) isa String
        @test dimension(a) isa Int
        @test dimension(a) == length(components(a))
        @test all(c -> c isa String, components(a))
    end
    # messages of the getters of something absent
    message(f, ocp) =
        try
            f(ocp)
            ""
        catch e
            @test e isa PreconditionError
            sprint(showerror, e)
        end
    pre = ct_pre(; q=2, time=(ind0=1, indf=2), objective=false)
    objective!(pre; lagrange=(t, x, u, v) -> 0.0)
    ocp = build(pre)
    @test occursin("has_mayer_cost", message(mayer, ocp))
    @test occursin("has_lagrange_cost", message(lagrange, build(ct_pre())))
    @test occursin("initial_time(ocp, v)", message(initial_time, ocp))
    @test occursin("final_time(ocp, v)", message(final_time, ocp))
end

@testset "test_model_types, test_variable_control_checks" begin
    @test isabstracttype(AbstractModel)
    @test Model <: AbstractModel
    @test isconcretetype(PreModel)
    for m in (0, 1), q in (0, 2), autonomous in (true, false), def in (true, false)
        pre = ct_pre(; m=m, q=q, autonomous=autonomous)
        def && OCM.definition!(pre, BlockDefinition(:(ẋ = A * x + B * u)))
        @test isnothing(control(pre)) == (m == 0)
        @test isnothing(variable(pre)) == (q == 0)
        ocp = build(pre)
        @test has_control(ocp) === (m > 0)
        @test is_control_free(ocp) === (m == 0)
        @test control_dependence(ocp) === (m > 0 ? WithControl() : ControlFree())
        @test has_variable(ocp) === (q > 0)
        @test variable_dependence(ocp) === (q > 0 ? WithVariable() : NoVariable())
        @test is_autonomous(ocp) === autonomous
        @test is_nonautonomous(ocp) === !autonomous
        @test has_abstract_definition(ocp) === def
        # absent arguments read as empty
        @test (control_dimension(ocp), variable_dimension(ocp)) == (m, q)
        @test control_name(ocp) == (m > 0 ? "u" : "")
        @test length(control_components(ocp)) == m
        @test variable_name(ocp) == (q > 0 ? "v" : "")
        @test length(variable_components(ocp)) == q
    end
end

@testset "test_model: build in steps" begin
    pre = PreModel()
    for step! in (
        pre -> time!(pre; t0=0.0, tf=1.0),
        pre -> state!(pre, 2),
        pre -> dynamics!(pre, (r, t, x, u, v) -> (r.=x; nothing)),
        pre -> objective!(pre, :min; mayer=(x0, xf, v) -> 0.0),
        pre -> time_dependence!(pre; autonomous=false),
    )
        # CTModels: PreconditionError, for the first missing part only
        @test_throws InconsistentModel build(pre)
        @test !isempty(validate(pre))
        step!(pre)
    end
    @test isempty(validate(pre))
    @test build(pre) isa Model
end

@testset "test_model: constraints by label" begin
    pre = ct_pre(; n=2, m=2, q=2)
    path!(r, t, x, u, v) = (r.=x .+ u .+ v .+ t; nothing)
    boundary!(r, x0, xf, v) = (r.=x0 .+ v .* (xf .- x0); nothing)
    path1!(r, t, x, u, v) = (r[1]=x[1] + u[1] + v[1] + t; nothing)
    boundary1!(r, x0, xf, v) = (r[1]=x0[1] + v[1] * (xf[1] - x0[1]); nothing)
    constraint!(pre, :path; f=path!, lb=[-0, -1], ub=[1, 2], label=:path)
    constraint!(pre, :boundary; f=boundary!, lb=[-2, -3], ub=[3, 4], label=:boundary)
    constraint!(pre, :state; rg=1:2, lb=[-4, -5], ub=[5, 6], label=:state)
    constraint!(pre, :control; rg=1:2, lb=[-6, -7], ub=[7, 8], label=:control)
    constraint!(pre, :variable; rg=1:2, lb=[-8, -9], ub=[9, 10], label=:variable)
    constraint!(pre, :path; f=path1!, lb=-10, ub=11, label=:path_1)
    constraint!(pre, :boundary; f=boundary1!, lb=-11, ub=12, label=:boundary_1)
    constraint!(pre, :state; rg=1, lb=-12, ub=13, label=:state_1)
    constraint!(pre, :control; rg=1, lb=-13, ub=14, label=:control_1)
    constraint!(pre, :variable; rg=1, lb=-14, ub=15, label=:variable_1)
    constraint!(pre, :state; rg=2, lb=-15, ub=16, label=:state_2)
    constraint!(pre, :control; rg=2, lb=-16, ub=17, label=:control_2)
    constraint!(pre, :variable; rg=2, lb=-17, ub=18, label=:variable_2)
    merged = (:warn, r"box constraints merged on component")
    ocp = @test_logs fill(merged, 6)... build(pre)

    t, x, u, v, x0, xf = 1, [2, 3], [4, 5], [6, 7], [1, 2], [3, 4]
    xu, bc = (t, x, u, v), (x0, xf, v)
    val, bval = x .+ u .+ v .+ t, x0 .+ v .* (xf .- x0)
    for (label, kind, args, value, lb, ub) in (
        (:path, :path, xu, val, [0, -1], [1, 2]),
        (:boundary, :boundary, bc, bval, [-2, -3], [3, 4]),
        (:state, :state, xu, x, [-4, -5], [5, 6]),
        (:control, :control, xu, u, [-6, -7], [7, 8]),
        (:variable, :variable, bc, v, [-8, -9], [9, 10]),
        (:path_1, :path, xu, val[1:1], [-10], [11]),
        (:boundary_1, :boundary, bc, bval[1:1], [-11], [12]),
        # boxes on one component: the bounds are those of the intersection
        (:state_1, :state, xu, x[1:1], [-4], [5]),
        (:control_1, :control, xu, u[1:1], [-6], [7]),
        (:variable_1, :variable, bc, v[1:1], [-8], [9]),
        (:state_2, :state, xu, x[2:2], [-5], [6]),
        (:control_2, :control, xu, u[2:2], [-7], [8]),
        (:variable_2, :variable, bc, v[2:2], [-9], [10]),
    )
        k, _, l, b = ct_constraint(ocp, label)
        @test (k, l, b) == (kind, lb, ub)
        @test ct_value(ocp, label, args...) == value
    end
    # more than CTModels: the bounds as declared are kept too
    @test constraint(ocp, :state_1).lb == [-12]
    # the functions take any number type
    xc = ComplexF64[2 + im, 3 + 2im]
    @test ct_value(ocp, :path, t, xc, u, v) == xc .+ u .+ v .+ t
    @test ct_value(ocp, :boundary, xc, xf, v) == xc .+ v .* (xf .- xc)
    # unknown label (CTModels: IncorrectArgument)
    @test_throws PreconditionError constraint(ocp, :nonexistent)
end

@testset "test_constraint_rows" begin
    pre = ct_pre(; n=2, m=1, q=2)
    two!(r, args...) = (r.=0; nothing)
    constraint!(pre, :path; f=two!, lb=[0, 0], ub=[1, 1], label=:c2)
    constraint!(pre, :boundary; f=two!, lb=0, ub=0, label=:b1)
    constraint!(pre, :state; rg=2, lb=-1, ub=1, label=:x2_box)
    constraint!(pre, :path; f=two!, lb=-1, ub=1, label=:c1)
    constraint!(pre, :boundary; f=two!, lb=[0, 0], ub=[0, 0], label=:b2)
    constraint!(pre, :control; rg=1, lb=-1, ub=1, label=:u_box)
    constraint!(pre, :state; rg=1, lb=0, ub=2, label=:x1_box)
    constraint!(pre, :state; rg=1, lb=0, ub=3, label=:x1_alias)
    constraint!(pre, :variable; rg=1:2, lb=[0, 0], ub=[1, 1], label=:v_box)
    ocp = build(pre; warn=false)
    for (label, kind, r) in (
        (:c2, :path, [1, 2]),
        (:c1, :path, [3]),
        (:b1, :boundary, [1]),
        (:b2, :boundary, [2, 3]),
        (:x2_box, :state, [2]),
        (:x1_box, :state, [1]),
        (:x1_alias, :state, [1]),
        (:u_box, :control, [1]),
        (:v_box, :variable, [1, 2]),
    )
        @test ct_constraint(ocp, label)[1:2] == (kind, r)
    end
end

@testset "test_unnamed_labels" begin
    f!(r, args...) = (r.=0; nothing)
    pre = ct_pre(; q=1)
    constraint!(pre, :path; f=f!, lb=0)
    constraint!(pre, :path; f=f!, lb=0, label=:mine)
    constraint!(pre, :boundary; f=f!, lb=0)
    constraint!(pre, :state; rg=1, lb=0)
    constraint!(pre, :control; lb=0)
    constraint!(pre, :variable; lb=0)
    unnamed = [:path_1, :boundary_1, :state_1, :control_1, :variable_1]
    ocp = build(pre)
    for p in (pre, ocp, copy(pre), PreModel(ocp), update_constraint(ocp, :path_1; lb=1))
        @test filter(l -> has_default_label(p, l), constraint_labels(p)) == unnamed
        @test_throws PreconditionError has_default_label(p, :nope)
    end
    # the same label, given by the user: named, and the models are equal
    remove_constraint!(pre, :variable_1)
    constraint!(pre, :variable; lb=0, label=:variable_1)
    @test !has_default_label(pre, :variable_1)
    @test has_default_label(ocp, :variable_1)       # the model is not changed
    @test build(pre) == ocp && hash(build(pre)) == hash(ocp)
end

@testset "test_inspection_callables: evaluation" begin
    pre = ct_pre(; n=2, m=1, q=2)
    constraint!(pre, :path; f=(r, t, x, u, v) -> (r[1]=x[1] + u; nothing), lb=0, label=:p)
    b!(r, x0, xf, v) = (r[1]=x0[1]; r[2]=xf[1]; nothing)
    constraint!(pre, :boundary; f=b!, lb=[0, 0], label=:bc)
    constraint!(pre, :state; rg=2:-1:1, lb=[0, 0], label=:x)
    constraint!(pre, :control; lb=0, label=:u)
    constraint!(pre, :variable; rg=2, lb=0, label=:v)
    ocp = build(pre)
    t, x, u, v = 0.0, [0.25, 2.0], 0.5, [0.3, 0.7]
    @test (@inferred constraint_function(ocp, :p)(t, x, u, v)) === 0.75
    @test (@inferred constraint_rows(ocp, :p))[1] === :path
    @test constraint_function(ocp, :bc)([1.0, 0.0], [3.0, 0.0], v) == [1.0, 3.0]
    @test constraint_function(ocp, :x)(t, x, u, v) == [2.0, 0.25]
    @test constraint_function(ocp, :u)(t, x, u, v) === 0.5
    @test constraint_function(ocp, :v)(x, x, v) === 0.7
    # the number type is that of the arguments
    @test constraint_function(ocp, :p)(t, big.(x), u, v) isa BigFloat
    @test constraint_function(ocp, :p)(0, [1, 2], 3, v) === 4.0
    @test constraint_function(ocp, :p)(0.0f0, Float32[1, 2], 3.0f0, nothing) === 4.0f0
    @test constraint_function(ocp, :p)(t, Any[1, 2.5], u, v) === 1.5
    @test constraint_function(ocp, :p)(t, Real[big(1), 2.5], u, v) isa BigFloat
    # labels as strings
    @test constraint_rows(ocp, "x") == (:state, [2, 1])
    @test constraint_bounds(ocp, "x") == constraint_bounds(ocp, :x)
    @test constraint_function(ocp, "u")(t, x, u, v) === 0.5
    @test constraint(ocp, "x") == constraint(ocp, :x) == constraint(pre, "x")
    @test !has_default_label(ocp, "x") && !has_default_label(pre, "x")
    for f in (constraint_function, constraint_rows, constraint_bounds)
        @test_throws PreconditionError f(ocp, :nope)
    end
    # the vectors returned are not those of the model
    constraint_rows(ocp, :p)[2][1] = 7
    constraint_bounds(ocp, :p)[1][1] = 7
    @test constraint_rows(ocp, :p) == (:path, [1])
    @test constraint_bounds(ocp, :p) == ([0.0], [Inf])
end

@testset "test_model: times" begin
    ocp = build(ct_pre(; time=(t0=0.5, tf=3.0)))
    @test has_fixed_initial_time(ocp) && has_fixed_final_time(ocp)
    @test !has_free_initial_time(ocp) && !has_free_final_time(ocp)
    @test (initial_time(ocp), final_time(ocp)) == (0.5, 3.0)
    ocp = build(ct_pre(; q=2, time=(ind0=1, indf=2)))
    @test has_free_initial_time(ocp) && has_free_final_time(ocp)
    @test (initial_time(ocp, [0.3, 2.5]), final_time(ocp, [0.3, 2.5])) == (0.3, 2.5)
    @test (initial_time_index(ocp), final_time_index(ocp)) == (1, 2)
    ocp = build(ct_pre(; q=1, time=(t0=0.0, indf=1)))
    @test final_time(ocp, 2.0) == 2.0                  # a scalar variable
    @test final_time(ocp, [2.0]) == 2.0
end

@testset "test_model: inference and allocations" begin
    ocp = build(ct_pre(; n=2, m=1, q=1))
    for f in (
        state,
        control,
        variable,
        times,
        dynamics,
        objective,
        constraints,
        time_dependence,
        is_autonomous,
        has_control,
        has_variable,
        criterion,
        mayer,
        initial_time,
        final_time,
    )
        @test (@inferred f(ocp)) !== missing
    end
    for f in (state_dimension, control_dimension, variable_dimension)
        @test (@inferred f(ocp)) isa Int
        @test allocs(f, ocp) == 0
    end
end

@testset "test_ocp" begin
    g(x0, xf, v) = sum(xf .- x0 .- v)
    f0(t, x, u, v) = sum(x .+ u .+ v .+ t)
    f!(r, t, x, u, v) = (r.=x .+ u .+ v .+ t; nothing)
    path_a!(r, t, x, u, v) = (r.=x .+ u .+ v .+ t; nothing)
    path_b!(r, t, x, u, v) = (r[1]=x[1] + u[1] + v[1] + t; nothing)
    boundary_a!(r, x0, xf, v) = (r.=x0 .+ v .* (xf .- x0); nothing)
    boundary_b!(r, x0, xf, v) = (r[1]=x0[1] - 1.0 + v[1] * (xf[1] - x0[1]); nothing)
    x0, xf, v = [1.0, 2.0], [3.0, 4.0], [5.0, 6.0]
    t, x, u = 7.0, [8.0, 9.0], [10.0, 11.0]
    for (tm, free0, freef) in (
            ((ind0=1, indf=2), true, true),
            ((t0=0.0, tf=10.0), false, false),
            ((t0=0.0, indf=2), false, true),
            ((ind0=1, tf=10.0), true, false),
        ),
        (crit, cost) in
        ((:min, (mayer=g,)), (:max, (lagrange=f0,)), (:min, (mayer=g, lagrange=f0)))

        pre = PreModel()
        variable!(pre, 2)
        time!(pre; tm...)
        state!(pre, 2, "y")
        control!(pre, 2)
        dynamics!(pre, f!)
        objective!(pre, crit; cost...)
        time_dependence!(pre; autonomous=false)
        constraint!(pre, :path; f=path_a!, lb=[0, 1], ub=[1, 2])
        constraint!(pre, :path; f=path_b!, lb=[3], ub=[3])
        constraint!(pre, :boundary; f=boundary_a!, lb=[0, 1], ub=[1, 2])
        constraint!(pre, :boundary; f=boundary_b!, lb=[3], ub=[3])
        for kind in (:state, :control, :variable)
            constraint!(pre, kind; lb=[0, 1], ub=[1, 2])
            constraint!(pre, kind; rg=2:2, lb=[1], ub=[1.5])
        end
        ocp = build(pre; warn=false)

        @test initial_time(ocp, [0.0, 10.0]) == 0.0
        @test final_time(ocp, [0.0, 10.0]) == 10.0
        @test (has_free_initial_time(ocp), has_fixed_initial_time(ocp)) == (free0, !free0)
        @test (has_free_final_time(ocp), has_fixed_final_time(ocp)) == (freef, !freef)
        @test time_name(ocp) == "t"
        @test (state_dimension(ocp), state_name(ocp)) == (2, "y")
        @test state_components(ocp) == ["y₁", "y₂"]
        @test (control_dimension(ocp), control_name(ocp)) == (2, "u")
        @test control_components(ocp) == ["u₁", "u₂"]
        @test (variable_dimension(ocp), variable_name(ocp)) == (2, "v")
        @test variable_components(ocp) == ["v₁", "v₂"]

        r = zeros(2)
        dynamics(ocp)(r, t, x, u, v)
        @test r == x .+ u .+ v .+ t
        @test criterion(ocp) == crit
        @test has_mayer_cost(ocp) == haskey(cost, :mayer)
        @test has_lagrange_cost(ocp) == haskey(cost, :lagrange)
        has_mayer_cost(ocp) && @test mayer(ocp)(x0, xf, v) == g(x0, xf, v)
        has_lagrange_cost(ocp) && @test lagrange(ocp)(t, x, u, v) == f0(t, x, u, v)

        @test dim_path_constraints_nl(ocp) == 3
        @test dim_boundary_constraints_nl(ocp) == 3
        for (b, args, value) in (
            (
                path_constraints_nl(ocp),
                (t, x, u, v),
                [x .+ u .+ v .+ t; x[1] + u[1] + v[1] + t],
            ),
            (
                boundary_constraints_nl(ocp),
                (x0, xf, v),
                [x0 .+ v .* (xf .- x0); x0[1] - 1 + v[1] * (xf[1] - x0[1])],
            ),
        )
            @test lower_bounds(b) == [0, 1, 3]
            @test upper_bounds(b) == [1, 2, 3]
            r = zeros(3)
            block_function(b)(r, args...)
            @test r == value
        end
        for (b, d) in (
            (state_constraints_box(ocp), dim_state_constraints_box(ocp)),
            (control_constraints_box(ocp), dim_control_constraints_box(ocp)),
            (variable_constraints_box(ocp), dim_variable_constraints_box(ocp)),
        )
            @test d == 2
            @test component_indices(b) == [1, 2]
            @test lower_bounds(b) == [0, 1]
            @test upper_bounds(b) == [1, 1.5]
        end
    end
end

@testset "test_control_zero" begin
    for q in (0, 1)
        pre = ct_pre(; n=2, m=0, q=q)
        constraint!(pre, :boundary; f=(r, x0, xf, v) -> (r[1]=x0[1]; nothing), lb=0, ub=0)
        constraint!(
            pre,
            :path;
            f=(r, t, x, u, v) -> (r[1]=x[1] + (q == 0 ? 0 : v); nothing),
            lb=0,
            ub=1,
        )
        ocp = build(pre)
        @test (state_dimension(ocp), control_dimension(ocp)) == (2, 0)
        @test variable_dimension(ocp) == q
        # the callbacks of a problem without control receive `nothing` in its place
        r = zeros(1)
        block_function(path_constraints_nl(ocp))(
            r, 0.0, [3.0, 4.0], nothing, q == 0 ? nothing : 2.0
        )
        @test r == [q == 0 ? 3.0 : 5.0]
        text = sprint(show, MIME"text/plain"(), ocp)
        @test !occursin("u(", text)
        @test occursin("x(t)", text)
    end
end

@testset "test_print" begin
    ex = quote
        ẋ(t) == u(t)
        ∫(0.5u(t)^2) → min
    end
    for q in (0, 2), autonomous in (true, false), def in (true, false)
        pre = ct_pre(; n=1, m=1, q=q, autonomous=autonomous)
        def && OCM.definition!(pre, BlockDefinition(ex))
        for p in (pre, build(pre))
            text = sprint(show, MIME"text/plain"(), p)
            @test occursin("ptimal control problem", text)
            @test occursin(autonomous ? "(autonomous" : "(non-autonomous", text)
            @test occursin("ẋ(t) == u(t)", text) == def
            @test occursin("v ∈ R²", text) == (q == 2)
        end
    end
end
