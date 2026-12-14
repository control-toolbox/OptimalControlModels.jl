# The same problem with other numbers: `with_bounds`, `with_times`, and `map_functions` without
# a pre-model, against the same changes made by `update_constraint` and `rebuild`.
module TestNumbers

using Test
using Logging
using LinearAlgebra: I, kron
using OptimalControlModels
using OptimalControlModels: OptimalControlModels as OCM
using OptimalControlModels.Quantum

function a_dynamics!(dx, t, x, u, v)
    dx[1] = x[2]
    dx[2] = u - 1 / x[1]^2
    dx[3] = -abs(u)
    return nothing
end
a_lagrange(t, x, u, v) = 0.5 * u^2
function a_path1!(val, t, x, u, v)
    val[1] = x[1] + u
    return nothing
end
function a_path2!(val, t, x, u, v)
    val[1] = x[1] * x[2]
    val[2] = x[3] - u
    return nothing
end
function a_boundary!(val, x0, xf, v)
    val[1] = x0[1]
    val[2] = x0[2]
    val[3] = xf[1]
    return nothing
end

# `weight` is captured by the Mayer cost: a closure over a number known at run time.
function premodel_a(tfmax::Float64, umax::Float64, weight::Float64)
    pre = PreModel()
    variable!(pre, 1, "tf")
    time!(pre; t0=0, indf=1)
    state!(pre, 3, "x", ["r", "s", "m"])
    control!(pre, 1)
    dynamics!(pre, a_dynamics!)
    objective!(pre, :min; mayer=(x0, xf, v) -> weight * v - xf[3], lagrange=a_lagrange)
    constraint!(pre, :state; rg=1:2, lb=[0.5, -10.0], ub=[5.0, 10.0], label=:x_box)
    constraint!(pre, :control; lb=-umax, ub=umax, label=:u_box)
    constraint!(pre, :variable; lb=0.1, ub=tfmax, label=:tf_box)
    constraint!(pre, :path; f=a_path1!, lb=-1.0, ub=8.0, label=:mixed)
    constraint!(pre, :path; f=a_path2!, lb=[-50.0, -Inf], ub=[50.0, 2.0], label=:pair)
    constraint!(pre, :boundary; f=a_boundary!, lb=[1.0, 0.0, 2.0], ub=[1.0, 0.0, 2.0])
    time_dependence!(pre; autonomous=true)
    return pre
end
function model_a(tfmax::Float64, umax::Float64, weight::Float64)
    return build(premodel_a(tfmax, umax, weight))
end

# ---------------------------------------------------------------------------------------
# Problem B: no control, no variable, fixed times, an interior time point, dynamics given
# by pieces (assembled into one function by `build`), Lagrange cost, maximised,
# non-autonomous, no constraint.
# ---------------------------------------------------------------------------------------

function b_row1!(dx, t, x, u, v)
    dx[1] = x[2]
    return nothing
end
function b_row2!(dx, t, x, u, v)
    dx[1] = -x[1] + sin(t)
    return nothing
end
b_lagrange(t, x, u, v) = x[1]^2 - t

function premodel_b(tf::Float64)
    pre = PreModel()
    time!(pre; t0=0.0, tf=tf)
    time_point!(pre, :t1; t=tf / 2)
    state!(pre, 2, "q", ["a", "b"])
    dynamics!(pre, 1, b_row1!)
    dynamics!(pre, 2, b_row2!)
    objective!(pre, :max; lagrange=b_lagrange)
    time_dependence!(pre; autonomous=false)
    return pre
end
model_b(tf::Float64) = build(premodel_b(tf))

# ---------------------------------------------------------------------------------------
# Problem C: state and control of dimension 1, both scalars in the callbacks.
# ---------------------------------------------------------------------------------------

function c_dynamics!(dx, t, x, u, v)
    dx[1] = -x + u
    return nothing
end
c_mayer(x0, xf, v) = (xf - 1)^2

function premodel_c(tf::Float64, umax::Float64)
    pre = PreModel()
    time!(pre; t0=0.0, tf=tf)
    state!(pre, 1)
    control!(pre, 1)
    dynamics!(pre, c_dynamics!)
    objective!(pre, :min; mayer=c_mayer)
    constraint!(pre, :control; lb=-umax, ub=umax)
    time_dependence!(pre; autonomous=true)
    return pre
end
model_c(tf::Float64, umax::Float64) = build(premodel_c(tf, umax))

const CNOT = [1 0 0 0; 0 1 0 0; 0 0 0 1; 0 0 1 0]
const SX, SY, SZ = spin_matrices(2)

# the infidelity of a gate, as a Mayer cost written by hand
struct Infidelity
    gate::Matrix{ComplexF64}
end
(c::Infidelity)(q0, qf, v) = 1 - abs2(sum(conj.(c.gate) .* qf)) / size(c.gate, 2)^2

drive_x(t, u, v) = u[1]
drive_y(t, u, v) = u[2]
function disk!(c, t, q, u, v)
    c[1] = u[1]^2 + u[2]^2
    return nothing
end

# Two spins and a gate, with the functional API: a propagator as state (a 4 × 4 complex
# matrix), two controls, three constant terms and two driven terms in the Hamiltonian, a
# path constraint on the controls, a box, a Mayer cost.
function premodel_two_spins(omega::Float64, bound::Float64, tf::Float64)
    pre = PreModel()
    time!(pre; t0=0.0, tf=tf)
    quantum_state!(pre, [2, 2], :propagator, "U")
    control!(pre, 2)
    initial_state!(pre, I)
    hamiltonian_term!(pre, 2, SZ, omega)
    hamiltonian_term!(pre, (1, 2), kron(SZ, SZ), 1.2)
    hamiltonian_term!(pre, (1, 2), kron(SZ, SX), 0.4)
    hamiltonian_term!(pre, 1, SX, drive_x; uses=:control, label=:drive_x)
    hamiltonian_term!(pre, 1, SY, drive_y; uses=:control, label=:drive_y)
    constraint!(pre, :path; f=disk!, ub=bound^2, label=:disk)
    constraint!(pre, :control; rg=1, lb=-1.0, ub=1.0, label=:box)
    objective!(pre, :min; mayer=Infidelity(ComplexF64.(CNOT)))
    time_dependence!(pre; autonomous=true)
    return pre
end
function two_spins(omega::Float64, bound::Float64, tf::Float64)
    return build(premodel_two_spins(omega, bound, tf))
end

quiet(f) = with_logger(f, NullLogger())
function reason(f)
    try
        f()
        return "no error"
    catch e
        return string(
            nameof(typeof(e)), ": ", (e isa InconsistentModel ? only(e.issues) : e).msg
        )
    end
end
other_end(tf) = pre -> time!(pre; t0=0.0, tf=tf, replace=true)

const A = model_a(4.0, 1.5, 3.0)
const C = model_c(2.0, 1.0)
@testset "static edits" begin
    @testset "bounds, functional API" begin
        for (l, kw) in (
            (:u_box, (lb=-0.5, ub=0.75)),
            (:u_box, (ub=2.0,)),
            (:tf_box, (ub=9,)),
            (:x_box, (lb=[0.25, -1],)),
            (:pair, (ub=[1.0, 2.0],)),
            (:mixed, (lb=-3.0,)),
            (:boundary_1, (lb=[1, 0, 3], ub=[1, 0, 3])),
        )
            new, ref = with_bounds(A, l; kw...), update_constraint(A, l; kw...)
            @test new == ref
            @test typeof(new) === typeof(A)
            for k in constraint_kinds(A)
                a, b = constraint_block(new, k), constraint_block(ref, k)
                @test lower_bounds(a) == lower_bounds(b) &&
                    upper_bounds(a) == upper_bounds(b)
            end
            @test constraint(new, l) == constraint(ref, l)
            @test build(PreModel(new)) == ref
        end
        @test A == model_a(4.0, 1.5, 3.0)                  # unchanged
        @test with_bounds(with_bounds(A, :tf_box; ub=5.0), :u_box; lb=-2.0, ub=2.0) ==
            model_a(5.0, 2.0, 3.0)
        @test @inferred(with_bounds(A, :u_box; ub=2.0)) isa Model
    end
    @testset "merged boxes" begin
        pre = premodel_a(4.0, 1.5, 3.0)
        constraint!(pre, :state; rg=3:-1:2, lb=[0.0, -5.0], ub=[4.0, 5.0], label=:again)
        constraint!(pre, :state; rg=[1, 3], lb=[0.0, 1.0], label=:low)
        M = quiet(() -> build(pre))
        for (l, kw) in (
            (:again, (ub=[3.0, 20.0],)),
            (:x_box, (lb=[0.75, -2.0],)),
            (:low, (lb=[2.0, 2.0], ub=[3.0, 3.0])),
        )
            new, ref = with_bounds(M, l; kw...), update_constraint(M, l; kw...)
            @test new == ref && typeof(new) === typeof(M)
            a, b = constraint_block(new, :state), constraint_block(ref, :state)
            @test lower_bounds(a) == lower_bounds(b) && upper_bounds(a) == upper_bounds(b)
            @test component_indices(a) == component_indices(b) &&
                row_labels(a) == row_labels(b)
        end
        @test reason(() -> with_bounds(M, :low; lb=[6.0, 1.0])) ==
            reason(() -> update_constraint(M, :low; lb=[6.0, 1.0]))
    end
    @testset "times" begin
        @test with_times(C; tf=3.0) == model_c(3.0, 1.0)
        @test typeof(with_times(C; tf=3)) === typeof(C)
        @test with_times(C; t0=0.0, tf=3.0) == rebuild(other_end(3.0), C)
        @test @inferred(with_times(C; tf=3.0)) isa Model
        @test with_times(C; tf=2.0) === C
        # a free final time, the initial one changed
        a, b = with_times(A; t0=0.5),
        rebuild(pre -> time!(pre; t0=0.5, indf=1, replace=true), A)
        @test a == b && typeof(a) === typeof(b) === typeof(A)
        B = model_b(2.0)                                   # interior time at 1
        @test with_times(B; tf=4.0) == rebuild(other_end(4.0), B)
    end
    @testset "refused times" begin
        B = model_b(2.0)
        for (f, text) in (
            (
                () -> with_times(C; tf=-1.0),
                "IncorrectArgument: t0 = 0.0 must be smaller than tf = -1.0",
            ),
            (() -> with_times(C; tf=Inf), "IncorrectArgument: tf must be finite"),
            (() -> with_times(C; tf="3"), "IncorrectArgument: tf must be a real number"),
            (
                () -> with_times(A; tf=1.0),
                "PreconditionError: tf is free: it is the component 1 of the variable",
            ),
            (
                () -> with_times(B; tf=0.5),
                "IncorrectArgument: the interior time point t1 = 1.0 is outside [0.0, 0.5]",
            ),
        )
            @test reason(f) == text
        end
    end
    @testset "refused bounds: the messages of update_constraint" begin
        for (l, kw) in (
            (:nope, (lb=1.0,)),
            (:u_box, (lb=2.0,)),
            (:u_box, (lb=NaN,)),
            (:u_box, (lb="a",)),
            (:pair, (ub=[-60.0, 1.0],)),
        )
            a = reason(() -> with_bounds(A, l; kw...))
            @test a != "no error"
            @test a == reason(() -> update_constraint(A, l; kw...))
        end
        @test startswith(
            reason(() -> with_bounds(A, :u_box; lb=[1.0, 2.0])), "IncorrectArgument: "
        )
        @test startswith(
            reason(() -> with_bounds(A, :pair; lb=[1.0, 2, 3], ub=[2.0, 3, 4])),
            "IncorrectArgument: bounds of length 3 for 2 rows",
        )
        @test with_bounds(A, :u_box) === A
        @test with_bounds(A, "u_box"; ub=2) == with_bounds(A, :u_box; ub=2)
    end
    @testset "no statement left" begin
        # the type is kept, and the model is that of `update_constraint`
        E = @update C begin
            x(t) ≤ 5, top
        end
        @test OCM.has_abstract_definition(E)
        new, ref = with_bounds(E, :top; ub=4.0), update_constraint(E, :top; ub=4.0)
        @test typeof(new) === typeof(E)
        @test new == ref && ref == new && hash(new) == hash(ref)
        @test !OCM.has_abstract_definition(new) && expression(new) === nothing
        @test sprint(show, MIME("text/plain"), new) == sprint(show, MIME("text/plain"), ref)
    end
    @testset "models of @def" begin
        umax = 1.0
        T = 2.0
        D = @def begin
            t ∈ [0, T], time
            x ∈ R², state
            u ∈ R, control
            -umax ≤ u(t) ≤ umax, u_box
            x(0) == [1, 0], start
            x(T) == [0, 0]
            ẋ(t) == [x₂(t), u(t)]
            0.5∫(u(t)^2) → min
        end
        new, ref = with_bounds(D, :u_box; lb=-3.0, ub=3.0),
        update_constraint(D, :u_box; lb=-3.0, ub=3.0)
        @test new == ref && typeof(new) === typeof(ref) === typeof(D)
        @test expression(new) == expression(ref)
        @test with_bounds(D, :u_box; ub=1.0) == D
        new, ref = with_times(D; tf=5.0), rebuild(other_end(5.0), D)
        @test new == ref && typeof(new) === typeof(ref) === typeof(D)
        @test expression(new) == expression(ref)
        @test sprint(show, MIME("text/plain"), new) == sprint(show, MIME("text/plain"), ref)
    end
end

struct Weighted{F} <: Function      # a function with a number of its own
    f::F
    c::Float64
end
(w::Weighted)(args...) = w.c * w.f(args...)
struct Scaled{F} <: Function        # the same, in place
    f!::F
    c::Float64
end
(w::Scaled)(r, args...) = (w.f!(r, args...); r .*= w.c; nothing)
old_way(w, ocp) = rebuild(pre -> OptimalControlModels.map_functions!(w, pre), ocp)
@testset "functions" begin
    w(f) =
        if f === a_lagrange
            Weighted(f, 2.0)
        elseif f === a_path2! || f === a_dynamics!
            Scaled(f, 3.0)
        else
            f
        end
    for (ocp, v) in (
        (A, w),
        (model_b(2.0), f -> f === b_row2! || f === b_row1! ? Scaled(f, 2.0) : f),
        (C, identity),
        (C, f -> f === c_mayer ? Weighted(f, 0.5) : f),
    )
        new, ref = OptimalControlModels.map_functions(v, ocp), old_way(v, ocp)
        @test new == ref && typeof(new) === typeof(ref)
        @test new.declared_time_dependence === ref.declared_time_dependence
        @test build(PreModel(new)) == ref
    end
    a2 = OptimalControlModels.map_functions(
        f -> f isa typeof(mayer(A)) ? mayer(model_a(4.0, 1.5, 7.0)) : f, A
    )
    @test a2 == model_a(4.0, 1.5, 7.0)
    @test typeof(a2) === typeof(A)
    umax = 1.0
    D = @def begin
        tf ∈ R, variable
        t ∈ [0, tf], time
        x ∈ R², state
        u ∈ R, control
        -umax ≤ u(t) ≤ umax, u_box
        x₁(t) + u(t) ≤ 1, mixed
        x(0) == [1, 0], start
        ∂(x₂)(t) == u(t)
        ∂(x₁)(t) == x₂(t)
        tf + 0.5∫(u(t)^2) → min
    end
    for v in (
        identity,
        f -> f === lagrange(D) ? Weighted(f, 2.0) : f,
        f -> f === dynamics_parts(D)[1][2] ? Scaled(f, 1.0) : f,
        f -> f === constraint(D, :mixed).f ? Scaled(f, 1.0) : f,
    )
        new, ref = OptimalControlModels.map_functions(v, D), old_way(v, D)
        @test new == ref && typeof(new) === typeof(ref)
        @test expression(new) == expression(ref)
        @test new.declared_time_dependence === ref.declared_time_dependence
    end
end

const Q = two_spins(1.0, 2.0, 3.0)
@testset "quantum model" begin
    new, ref = with_bounds(Q, :box; lb=-2.0, ub=0.5),
    update_constraint(Q, :box; lb=-2.0, ub=0.5)
    @test new == ref && typeof(new) === typeof(ref) === typeof(Q)
    @test lower_bounds(constraint_block(new, :control)) ==
        lower_bounds(constraint_block(ref, :control))
    new, ref = with_bounds(Q, :disk; ub=9.0), update_constraint(Q, :disk; ub=9.0)
    @test new == ref && typeof(new) === typeof(ref) === typeof(Q)
    new, ref = with_times(Q; tf=5.0),
    rebuild(pre -> time!(pre; t0=0.0, tf=5.0, replace=true), Q)
    @test new == ref && typeof(new) === typeof(ref) === typeof(Q)
    @test @inferred(with_bounds(Q, :box; ub=0.5)) isa typeof(Q)
    @test @inferred(with_times(Q; tf=5.0)) isa typeof(Q)
    w(f) = f
    @test OptimalControlModels.map_functions(w, Q) == Q           # through rebuild, as today
end

# a definition made outside the package
struct TextDefinition <: OCM.AbstractDefinition
    text::String
end
function OCM.PreModels.current_definition(d::TextDefinition, pre::PreModel)
    if constraint(pre, :u_box).ub == [1.5] && last(time_points(pre)[1:2]) isa OCM.FreeTime
        d
    else
        OCM.EmptyDefinition()
    end
end
Base.copy(d::TextDefinition) = d

@testset "the definition of another parser" begin
    T = rebuild(pre -> OCM.definition!(pre, TextDefinition("A"); replace=true), A)
    @test OCM.definition(T) == TextDefinition("A")
    @test OCM.definition(with_bounds(T, :tf_box; ub=5.0)) == TextDefinition("A")
    for (new, ref) in (
        (with_bounds(T, :u_box; ub=1.0), update_constraint(T, :u_box; ub=1.0)),
        (OCM.map_functions(identity, T), old_way(identity, T)),
        (
            with_times(T; t0=-1.0),
            rebuild(pre -> time!(pre; t0=-1.0, indf=1, replace=true), T),
        ),
    )
        @test new == ref && OCM.definition(new) == OCM.definition(ref)
    end
    @test with_bounds(T, :u_box) === T
end

# the time dependence after `map_functions` is the one given by `rebuild`
@testset "functions: time dependence" begin
    still = @def begin
        t ∈ [0, 1], time
        x ∈ R, state
        ẋ(t) == x(t)
        x(1) → min
    end
    moving = @def begin
        t ∈ [0, 1], time
        x ∈ R, state
        ẋ(t) == t * x(t)
        x(1) → min
    end
    by_hand(dx, t, x, u, v) = (dx[1]=x; nothing)
    declared = rebuild(pre -> time_dependence!(pre; autonomous=true), still)
    for ocp in (still, moving, declared)
        for f in (dynamics(still), dynamics(moving), by_hand)
            w(g) = g === dynamics(ocp) ? f : g
            new, ref = OCM.map_functions(w, ocp), old_way(w, ocp)
            @test new == ref && typeof(new) === typeof(ref)
            @test new.declared_time_dependence === ref.declared_time_dependence
            @test time_dependence(new) === time_dependence(ref)
            @test build(PreModel(new)) == new
            for g in (dynamics(still), dynamics(moving), by_hand)      # twice
                w2(h) = h === dynamics(new) ? g : h
                new2, ref2 = OCM.map_functions(w2, new), old_way(w2, ref)
                @test new2 == ref2 && build(PreModel(new2)) == new2
                @test new2.declared_time_dependence === ref2.declared_time_dependence
            end
        end
    end
    @test is_nonautonomous(
        OCM.map_functions(g -> g === dynamics(still) ? dynamics(moving) : g, still)
    )
    @test @inferred(OCM.map_functions(identity, A)) isa Model
    @test @inferred(OCM.map_functions(identity, still)) == still
    @test @inferred(OCM.map_functions(identity, moving)) == moving
    # a function written for other dimensions is refused as `build` does
    plane = @def begin
        t ∈ [0, 1], time
        x ∈ R², state
        ẋ(t) == x(t)
        x₂(1) → min
    end
    # a cost that does not fit the state
    wrong(h) = h === mayer(still) ? Expectation([1 0 0; 0 1 0; 0 0 1]) : h
    @test reason(() -> OCM.map_functions(wrong, still)) ==
        reason(() -> old_way(wrong, still)) !=
        "no error"
    for (f, g) in ((dynamics, dynamics), (mayer, mayer))
        w(h) = h === f(still) ? g(plane) : h
        @test reason(() -> OCM.map_functions(w, still)) ==
            reason(() -> old_way(w, still)) !=
            "no error"
    end
end

@testset "more than 32 pieces, and the type of the numbers" begin
    n = 40
    pre = PreModel()
    time!(pre; t0=0, tf=1)
    state!(pre, n)
    for i in 1:n
        dynamics!(pre, i, (dx, t, x, u, v) -> (dx[1]=x[i]; nothing))
        constraint!(
            pre, :path; f=(c, t, x, u, v) -> (c[1]=x[i]; nothing), ub=i, label=Symbol(:c, i)
        )
    end
    objective!(pre, :min; mayer=(x0, xf, v) -> xf[1])
    time_dependence!(pre; autonomous=true)
    big = build(pre)
    @test @inferred(OCM.map_functions(identity, big)) == big
    @test @inferred(with_bounds(big, :c35; ub=2)) == update_constraint(big, :c35; ub=2)
    # the bounds are converted, also when the model is built again
    pre = PreModel()
    time!(pre; t0=0, tf=1)
    state!(pre, 1)
    dynamics!(pre, (dx, t, x, u, v) -> (dx[1]=x; nothing))
    objective!(pre, :min; mayer=(x0, xf, v) -> xf)
    constraint!(pre, :state; lb=-1.0f0, ub=1.0f0, label=:u_box)
    time_dependence!(pre; autonomous=true)
    small = build(pre)
    OCM.definition!(pre, TextDefinition("B"))
    for ocp in (small, build(pre))
        new = with_bounds(ocp, :u_box; ub=0.5)
        @test upper_bounds(constraint_block(new, :state)) isa Vector{Float32}
        @test upper_bounds(constraint_block(new, :state)) == [0.5]
    end
end

# a declaration and a kind without the methods of the interface
struct BareKind <: OCM.Constraints.AbstractConstraintKind end
struct BareDeclaration{T} <: OCM.Constraints.AbstractConstraintDeclaration
    kind::BareKind
    lb::Vector{T}
    ub::Vector{T}
end

@testset "the bounds that are kept" begin
    # two boxes of different types: those of the model are in the larger one
    pre = PreModel()
    time!(pre; t0=0, tf=1)
    state!(pre, 2)
    dynamics!(pre, (dx, t, x, u, v) -> (dx.=x; nothing))
    objective!(pre, :min; mayer=(x0, xf, v) -> xf[1])
    constraint!(pre, :state; rg=1, lb=-1.0f0, ub=1.0f0, label=:single)
    constraint!(pre, :state; rg=2, lb=-1.0, ub=1.0, label=:double)
    constraint!(pre, :state; rg=2, lb=big(-2.0), label=:big)
    time_dependence!(pre; autonomous=true)
    ocp = build(pre; warn=false)
    for label in (:single, :double)
        new = with_bounds(ocp, label; ub=0.5)
        @test typeof(new) === typeof(ocp)
        @test constraint_bounds(new, label) == ([-1], [0.5])
    end
    ctx = "test"
    d = BareDeclaration(BareKind(), [1 // 2], [3 // 2])
    @test_throws PreconditionError OCM.Editing._declared(Float64, d, :lb, ctx)
    # an interface without its methods says which one is missing
    @test_throws NotImplemented OCM.Constraints.declaration_keywords(d)
    @test_throws NotImplemented OCM.Constraints.multiplier_shape(BareKind())
    @test !OCM.Editing.has_plain_bounds(BareKind())
end

@testset "a model without constraints" begin
    pre = PreModel()
    time!(pre; t0=0, tf=1)
    state!(pre, 1)
    dynamics!(pre, (dx, t, x, u, v) -> (dx[1]=x; nothing))
    objective!(pre, :min; mayer=(x0, xf, v) -> xf)
    time_dependence!(pre; autonomous=true)
    e = try
        with_bounds(build(pre), :u_box; ub=1)
    catch err
        err
    end
    @test e isa PreconditionError && e.suggestion == "no constraint is declared"
end

@testset "the kinds that keep to update_constraint" begin
    qu = add_constraint(
        Q, :point; f=(c, q, v) -> (c[1]=real(q[1]); nothing), lb=0, ub=1, label=:end_point
    )
    @test startswith(reason(() -> with_bounds(qu, :end_point; ub=0.5)), "NotImplemented: ")
    @test with_bounds(qu, :box; ub=0.5) == update_constraint(qu, :box; ub=0.5)
    # the other kinds of the quantum models
    qu = rebuild(Q) do pre
        constraint!(
            pre, :input; f=(c, t, u, v) -> (c[1]=u[1] + u[2]; nothing), ub=1, label=:sum
        )
    end
    @test with_bounds(qu, :sum; ub=0.5) == update_constraint(qu, :sum; ub=0.5)
    @test @inferred(with_times(qu; tf=4.0)) isa typeof(qu)
    # a constraint at an interior time, which must not be the initial one
    qu = rebuild(Q) do pre
        time_point!(pre, :t1; t=1.0)
        constraint!(
            pre,
            :point;
            time="t1",
            f=(c, q, v) -> (c[1]=real(q[1]); nothing),
            ub=1,
            label=:mid,
        )
    end
    @test with_times(qu; t0=0.5) ==
        rebuild(pre -> time!(pre; t0=0.5, tf=3.0, replace=true), qu)
    @test @inferred(with_times(qu; t0=0.5)) isa typeof(qu)
    # the time point becomes the final one: the same structure
    @test with_times(qu; tf=1.0) ==
        rebuild(pre -> time!(pre; t0=0.0, tf=1.0, replace=true), qu)
    @test reason(() -> with_times(qu; t0=1.0)) ==
        reason(() -> rebuild(pre -> time!(pre; t0=1.0, tf=3.0, replace=true), qu)) !=
        "no error"
end

end # module
