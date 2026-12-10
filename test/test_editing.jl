using OptimalControlModels.TestKit: problem

quiet(f) = with_logger(f, NullLogger())

@testset "pre-model: remove and update" begin
    pre = problem(:goddard).pre
    remove_constraint!(pre, :v_box)
    @test !(:v_box in constraint_labels(pre))
    @test_throws PreconditionError remove_constraint!(pre, :v_box)
    update_constraint!(pre, :m_box; lb=0.5)
    @test constraint(pre, :m_box).lb == [0.5] && constraint(pre, :m_box).ub == [1.0]
    update_constraint!(pre, :r_min; rg=2, lb=0)
    @test constraint(pre, :r_min).rg == 2:2
    # position kept
    @test constraint_labels(pre) == [:endpoints, :r_min, :m_box, :u_box, :tf_min]
    newf(c, x0, xf, v) = (c.=0; nothing)
    update_constraint!(pre, :endpoints; f=newf)
    @test constraint(pre, :endpoints).f === newf
    # checks of constraint!
    @test_throws IncorrectArgument update_constraint!(pre, :m_box; lb=2)        # lb > ub
    @test_throws IncorrectArgument update_constraint!(pre, :endpoints; rg=1)    # rg on nonlinear
    @test_throws IncorrectArgument update_constraint!(pre, :m_box; rg=1:2)      # bounds length
    @test_throws IncorrectArgument update_constraint!(pre, :m_box; label=:x)    # unknown keyword
    @test_throws PreconditionError update_constraint!(pre, :nope; lb=0)
    @test constraint(pre, :m_box).lb == [0.5]                                  # failed updates change nothing
end

@testset "built model: add, remove, update, rebuild" begin
    ocp = quiet(() -> build(problem(:double_integrator_time).pre))
    ocp2 = quiet(() -> add_constraint(ocp, :state; rg=2, lb=-1, ub=1, label=:v_max))
    @test :v_max in constraint_labels(ocp2)
    @test !(:v_max in constraint_labels(ocp))
    @test dim_state_constraints_box(ocp2) == 1 && dim_state_constraints_box(ocp) == 0
    ocp3 = remove_constraint(ocp2, :v_max)
    @test ocp3 == ocp
    ocp4 = update_constraint(ocp, :control_1; lb=-2)
    @test control_constraints_box(ocp4).lb == [-2.0]
    @test control_constraints_box(ocp).lb == [-1.0]
    # rebuild with any edit, including replace=true
    g!(dx, t, x, u, v) = (dx[1]=x[2]; dx[2]=2u; nothing)
    ocp5 = rebuild(ocp) do pre
        dynamics!(pre, g!; replace=true)
        objective!(pre, :min; mayer=(x0, xf, v) -> 2v, replace=true)
    end
    @test dynamics(ocp5) === g!
    @test mayer(ocp5)(0, 0, 1.5) == 3.0
    @test dynamics(ocp) !== g!
    # an edit that breaks consistency is reported by build
    @test_throws InconsistentModel rebuild(pre -> (remove_variable!(pre)), ocp)
end

@testset "replace: dimension changes" begin
    # state dimension grows: dynamics and full-range box no longer fit
    pre = problem(:goddard).pre
    constraint!(pre, :state; lb=[1, 0, 0], label=:all)
    state!(pre, 4; replace=true)
    issues = validate(pre)
    @test any(occursin(":all", i.reason) for i in issues)
    @test_throws InconsistentModel build(pre)
    state!(pre, 3, "x", ["r", "v", "m"]; replace=true)
    @test isempty(validate(pre))
    # partial dynamics after a change of dimension
    pre = problem(:partial_dynamics).pre
    state!(pre, 2; replace=true)
    @test !isempty(validate(pre))
    dynamics!(pre, (dx, t, x, u, v) -> nothing; replace=true)
    remove_constraint!(pre, :boundary_1)
    @test isempty(validate(pre))
    @test state_dimension(build(pre)) == 2
    # free time and variable
    pre = problem(:free_times).pre
    time!(pre; ind0=1, tf=5, replace=true)
    variable!(pre, 1, "T"; replace=true)
    remove_constraint!(pre, :variable_1)       # bounded component 2
    @test isempty(validate(pre))
    ocp = build(pre)
    @test has_free_initial_time(ocp) && has_fixed_final_time(ocp)
    @test final_time(ocp) == 5.0
end

# from the review of pull request #6
@testset "update_constraint!: one-sided bounds, context of the errors, codim_f" begin
    pre = problem(:goddard).pre
    update_constraint!(pre, :r_min; rg=1:2, lb=[0, 0])          # one-sided: ub follows
    @test constraint(pre, :r_min).ub == [Inf, Inf]
    err = try
        update_constraint!(pre, :m_box; lb=2)
    catch e
        e
    end
    @test err.context == "update_constraint!(pre, :m_box)"
    update_constraint!(
        pre, :endpoints; f=(c, x0, xf, v) -> nothing, lb=zeros(3), ub=zeros(3), codim_f=3
    )
    @test dimension(constraint(pre, :endpoints)) == 3
    err = try
        remove_constraint!(PreModel(), :x)
    catch e
        e
    end
    @test err.suggestion == "no constraint is declared"
end

using OptimalControlModels:
    map_functions, map_functions!, NonlinearDeclaration, BoxDeclaration, assemble_dynamics

# map_functions: a callable wrapper, so that wrapped callbacks can be told apart
struct Tagged{F}
    f::F
end
(w::Tagged)(a...) = w.f(a...)
struct UnknownTerm <: OptimalControlModels.AbstractObjectiveTerm end
struct UnknownDynamics <: OptimalControlModels.AbstractDynamics end
struct UnknownDeclaration <: OptimalControlModels.AbstractConstraintDeclaration end

@testset "map_functions" begin
    # built model: every callback wrapped, values unchanged, ocp unchanged
    ocp = quiet(() -> build(problem(:free_times).pre))
    ocp2 = map_functions(Tagged, ocp)
    @test dynamics(ocp2) isa Tagged && mayer(ocp2) isa Tagged && lagrange(ocp2) isa Tagged
    @test !(dynamics(ocp) isa Tagged) && !(mayer(ocp) isa Tagged)
    @test mayer(ocp2)(1.0, 2.0, [0.5, 3.0]) == mayer(ocp)(1.0, 2.0, [0.5, 3.0])
    @test lagrange(ocp2)(0.0, 2.0, 1.0, [0.5, 3.0]) == 4.0
    pre, pre2 = PreModel(ocp), PreModel(ocp2)
    @test constraint_labels(pre2) == constraint_labels(pre)
    for l in constraint_labels(pre)
        d, d2 = constraint(pre, l), constraint(pre2, l)
        d isa NonlinearDeclaration &&
            @test d2.f isa Tagged && d2.f.f === d.f && d2.lb == d.lb && d2.ub == d.ub
        d isa BoxDeclaration && @test d2 == d
    end
    @test variable_constraints_box(ocp2).lb == variable_constraints_box(ocp).lb
    # pre-model, partial dynamics
    pre = problem(:partial_dynamics).pre
    f = assemble_dynamics(pre.dynamics, 3)
    map_functions!(Tagged, pre)
    @test all(last(p) isa Tagged for p in pre.dynamics.parts)
    @test first.(pre.dynamics.parts) == [3:3, 1:2]
    dx, dx2 = zeros(3), zeros(3)
    f(dx, 0.0, [1.0, 2.0, 3.0], [4.0, 5.0], nothing)
    assemble_dynamics(pre.dynamics, 3)(dx2, 0.0, [1.0, 2.0, 3.0], [4.0, 5.0], nothing)
    @test dx2 == dx
    @test only(OptimalControlModels.terms(pre.objective)) isa
        OptimalControlModels.LagrangeTerm
    @test only(OptimalControlModels.terms(pre.objective)).f0 isa Tagged
    @test build(pre) isa Model
    # empty pre-model: nothing to map
    @test map_functions!(Tagged, PreModel()) === nothing
    # families without a method: an error, not a silent skip
    @test_throws NotImplemented map_functions(Tagged, UnknownTerm())
    @test_throws NotImplemented map_functions(Tagged, UnknownDynamics())
    @test_throws NotImplemented map_functions(Tagged, UnknownDeclaration())
    e = try
        map_functions(Tagged, UnknownTerm())
    catch e
        e
    end
    @test e.required_method == "map_functions(w, t::UnknownTerm)"
    @test_throws NotImplemented map_functions(
        Tagged, OptimalControlModels.ObjectiveFunction(:min, (UnknownTerm(),))
    )
    # all or nothing: a declaration without a method leaves the pre-model unchanged
    pre = problem(:free_times).pre
    dyn, labels = pre.dynamics, constraint_labels(pre)
    pre.constraints[:unknown] = UnknownDeclaration()
    @test_throws NotImplemented map_functions!(Tagged, pre)
    @test pre.dynamics === dyn
    @test !any(
        constraint(pre, l) isa NonlinearDeclaration && constraint(pre, l).f isa Tagged for
        l in labels
    )
    # no shared bounds with the declarations read before
    pre = problem(:free_times).pre
    old = [constraint(pre, l) for l in constraint_labels(pre)]
    map_functions!(Tagged, pre)
    for (l, d) in zip(constraint_labels(pre), old)
        @test constraint(pre, l).lb !== d.lb && constraint(pre, l).lb == d.lb
    end
end

@testset "a merge on another component is reported" begin
    pre = PreModel()
    time!(pre; t0=0, tf=1)
    state!(pre, 2)
    dynamics!(pre, (dx, t, x, u, v) -> (dx.=x; nothing))
    objective!(pre; mayer=(x0, xf, v) -> 0.0)
    time_dependence!(pre; autonomous=true)
    constraint!(pre, :state; rg=1, lb=0, ub=2, label=:a)
    constraint!(pre, :state; rg=1:2, lb=[1, 1], ub=[3, 3], label=:b)
    ocp = @test_logs (:warn, r"component x₁") build(pre)
    # the labels :a and :b, already merged on x₁, are merged on x₂ too: one warning, for x₂
    ocp2 = @test_logs (:warn, r"component x₂") update_constraint(
        ocp, :a; rg=1:2, lb=[0, 0], ub=[2, 2]
    )
    @test lower_bounds(state_constraints_box(ocp2)) == [1, 1]
    # fewer labels on a component: not a new merge
    ocp3 = add_constraint(ocp2, :state; rg=2, lb=0, label=:c)
    @test_logs remove_constraint(ocp3, :c)
    # the same merge, with other bounds: already reported
    @test_logs update_constraint(ocp, :a; lb=0.5)
end
