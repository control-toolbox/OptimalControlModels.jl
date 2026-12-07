# Coverage of CTParser: the problems of its tests and the cases of its issues, written again as
# tests of the syntax only (source: control-toolbox/CTParser.jl, v0.9.7, MIT licence, see LICENSE
# in this folder). Nothing here is solved nor discretised: a block is read, and the values of its
# functions are compared with functions written by hand.
#
# - components and ranges: the cases of its pull request 251 (issue 260), for the state, the
#   control and the variable, in every place where they can be written;
# - formulas: those of test_onepass_exa.jl and test_dynamics_exa.jl;
# - problems: a problem written with vectors and by components;
# - issues: one case for each issue about the syntax. See legacy.md, §9.
module CTParserCoverage

using Test
using OptimalControlModels
using OptimalControlModels: ParsingError

const T = 0.7
const X, U, V = [1.0, 2.0, 3.0, 4.0, 5.0],
[0.1, 0.2, 0.3, 0.4, 0.5],
[6.0, 7.0, 8.0, 9.0, 10.0]
const XF = [-1.0, 3.0, -5.0, 7.0, -9.0]

# `invokelatest`: some blocks are made from expressions, inside a test set
function con(ocp, label, args...)
    return vcat(Base.invokelatest(constraint_function(ocp, label), args...))
end
function dyn(ocp, t, x, u, v)
    r = fill(NaN, state_dimension(ocp))
    Base.invokelatest(dynamics(ocp), r, t, x, u, v)
    return r
end
thrown(f) =
    try
        f()
        nothing
    catch e
        e
    end
function kind(ocp, l)
    return only(
        k for k in constraint_kinds(ocp) if
        l in reduce(vcat, row_labels(constraint_block(ocp, k)))
    )
end

# `x`, `x[2]`, `x₂`, … for an argument `s`, and the components that it selects
const n, k = 5, 2
function forms(s)
    return [
        s => 1:5,
        :($s[2]) => 2,
        Symbol(s, "₂") => 2,
        Symbol(s, "2") => 2,
        :($s[k]) => 2,
        :($s[1:3]) => 1:3,
        :($s[2:3]) => 2:3,
        :($s[2:end]) => 2:5,
        :($s[1:end]) => 1:5,
        :($s[1:n]) => 1:5,
        :($s[k:n]) => 2:5,
        :($s[1:2:5]) => 1:2:5,
        :($s[[4, 1]]) => [4, 1],
    ]
end

@testset "components and ranges: $x" for ((x, i), (u, _), (v, _)) in
                                         zip(forms(:x), forms(:u), forms(:v))
    # bounds of the length of the selection
    ub = i isa Int ? 20.0 : collect(21.0:(20 + length(i)))
    ocp = @eval @def begin
        v ∈ R⁵, variable
        t ∈ [0, 1], time
        x ∈ R^n, state
        u ∈ R⁵, control
        $x(0) == $ub, initial
        $x(1) == $ub, final
        $x(t) ≤ $ub, state_box
        $u(t) ≤ $ub, control_box
        -$ub ≤ $v ≤ $ub, variable_box
        sum($x(t)) + 2sum($u(t)) + 3sum($v) ≤ 1, path
        sum($x(0)) - sum($x(1)) + sum($v) ≤ 1, boundary
        ẋ(t) == sum($x(t)) * u(t)
        sum($x(0)) + 2sum($x(1)) + ∫(sum($x(t) .^ 2) + sum($u(t)) + sum($v)) → min
    end
    b = vcat(ub)
    @test con(ocp, :initial, X, XF, V) == vcat(X[i])
    @test con(ocp, :final, X, XF, V) == vcat(XF[i])
    @test constraint_bounds(ocp, :initial) == (b, b)
    for (l, K) in
        (:state_box => :state, :control_box => :control, :variable_box => :variable)
        @test kind(ocp, l) === K
        @test constraint_bounds(ocp, l) ==
            (l === :variable_box ? -b : fill(-Inf, length(b)), b)
        # each bound on its component, also when the selection is not sorted
        block = constraint_block(ocp, K)
        @test Dict(zip(component_indices(block), upper_bounds(block))) ==
            Dict(zip(vcat(i), b))
    end
    @test con(ocp, :path, T, X, U, V) ≈ [sum(X[i]) + 2sum(U[i]) + 3sum(V[i])]
    @test con(ocp, :boundary, X, XF, V) ≈ [sum(X[i]) - sum(XF[i]) + sum(V[i])]
    @test dyn(ocp, T, X, U, V) ≈ sum(X[i]) * U
    @test mayer(ocp)(X, XF, V) ≈ sum(X[i]) + 2sum(XF[i])
    @test lagrange(ocp)(T, X, U, V) ≈ sum(abs2, X[i]) + sum(U[i]) + sum(V[i])
end

@testset "dynamics on components: $lhs" for (lhs, i) in [
    :(∂(x[2])) => 2,
    :(∂(x₂)) => 2,
    :(∂(x2)) => 2,
    :(ẋ₂) => 2,
    :(ẋ2) => 2,
    :(ẋ[2]) => 2,
    :(∂(x[k])) => 2,
    :(∂(x[1:3])) => 1:3,
    :(ẋ[1:3]) => 1:3,
    :(∂(x[2:end])) => 2:5,
    :(∂(x[1:end])) => 1:5,
    :(∂(x[1:n])) => 1:5,
    :(∂(x[1:2:5])) => 1:2:5,
]
    others = setdiff(1:5, i)
    rest = isempty(others) ? [] : [:(∂(x[$others])(t) == -x[$others](t))]
    rhs = i isa Int ? :(u[2](t)) : :(u[$(collect(i))](t))
    ocp = @eval @def begin
        t ∈ [0, 1], time
        x ∈ R⁵, state
        u ∈ R⁵, control
        $lhs(t) == $rhs
        $(rest...)
        x₁(1) → min
    end
    r = -X
    r[vcat(i)] = U[vcat(i)]
    @test dyn(ocp, T, X, U, nothing) == r
end

@testset "`end` is shown as it is written" begin
    ocp = @def begin
        t ∈ [0, 1], time
        x ∈ R³, state
        ẋ(t) == -x(t)
        x[2:end](0) == [0, 0]
        sum(x[begin:end](t)) ≤ 1
        sum(x[2:end](1)) → min
    end
    s = sprint(show, MIME("text/plain"), ocp)
    @test occursin("x[2:end](0)", s) && occursin("sum(x[begin:end](t))", s)
    @test !occursin("var\"", s)
    for e in (
        "x[[1, end]](t)", "x[idx[end]](0)", "x[2 * (k + 1):end](t)", "f(x[[1, end]](t))[1]"
    )
        @test OptimalControlModels.Syntax.text(Meta.parse(e)) == e
    end
end

# formulas with functions of the user, matrices, and whole vectors
const A, B, Q = [0.0 1.0; -1.0 0.0], [0.0, 1.0], [2.0 1.0; 0.0 3.0]
f(x, u) = sum(x) + sum(u)
g(x) = x[1]^2 + x[2]^2
h(u) = sum(abs2, u)
dot(a, b) = sum(a .* b)
x̂, ŷ, û = [1.0, 2.0, 3.0], [4.0, 5.0, 6.0], [0.5, -2.0]

@testset "formulas of the dynamics" begin
    for (ocp, r) in [
        (@def begin
            t ∈ [0, 1], time
            x ∈ R³, state
            u ∈ R², control
            ∂(x)(t) == [sum(x[1:2](t)) + sum(u(t)), f(x(t), u(t)), g(x[1:2](t))]
            x₁(1) => min
        end) => [1.5, 4.5, 5],
        (@def begin
            t ∈ [0, 1], time
            x ∈ R³, state
            u ∈ R², control
            ∂(x₁)(t) == sum(x[1:2](t)) + sum(u(t))
            ∂(x₂)(t) == f(x(t), u(t))
            ∂(x₃)(t) == g(x[1:2](t))
            x₁(1) => min
        end) => [1.5, 4.5, 5],
    ]
        @test dyn(ocp, T, x̂, û, nothing) == r
    end
    for ocp in [
        (@def begin
            t ∈ [0, 1], time
            x ∈ R², state
            u ∈ R, control
            ẋ(t) == A * x(t) + u(t) * B
            0.5∫(x(t)' * Q * x(t) + u(t)' * 2 * u(t)) → min
        end),
        (@def begin
            t ∈ [0, 1], time
            x ∈ R², state
            u ∈ R, control
            ∂(x₁)(t) == A[1, :]' * x(t) + u(t) * B[1]
            ∂(x₂)(t) == dot(A[2, :], x(t)) + u(t) * B[2]
            0.5∫(2x₁(t)^2 + x₁(t) * x₂(t) + 3x₂(t)^2 + 2u(t)^2) → min
        end),
    ]
        @test dyn(ocp, T, [1.0, 2.0], 3.0, nothing) == [2, 2]
        @test lagrange(ocp)(T, [1.0, 2.0], 3.0, nothing) == 17
    end
end

@testset "functions of the user in costs and constraints" begin
    c(x0, xf) = [x0[1], xf[2]]
    ocp = @def begin
        t ∈ [0, 1], time
        x ∈ R³, state
        u ∈ R², control
        ẋ(t) == sum(u(t)) * x(t)
        c(x(0), x(1)) == [-1, 0], ends
        f(x(0), [0, 0]) + f(x(1), [0, 0]) == 15, sums
        sum(x[1:2](0)) - sum(x[2:3](1)) == -8, ranges
        f(x(t), u(t)) ≤ 10, path
        h(u(t)) ≤ 5, control
        (f(x(0), [0, 0]) + sum(x(1))^2) + 0.5∫(f(x(t), u(t))^2 + h(u(t))) → min
    end
    @test con(ocp, :ends, x̂, ŷ, nothing) == [1, 5]
    @test con(ocp, :sums, x̂, ŷ, nothing) == [21]
    @test con(ocp, :ranges, x̂, ŷ, nothing) == [-8]
    @test con(ocp, :path, T, x̂, û, nothing) == [4.5]
    @test con(ocp, :control, T, x̂, û, nothing) == [4.25]
    @test kind(ocp, :ends) === kind(ocp, :sums) === :boundary
    @test kind(ocp, :path) === kind(ocp, :control) === :path
    @test mayer(ocp)(x̂, ŷ, nothing) == 6 + 15^2
    @test lagrange(ocp)(T, x̂, û, nothing) == 0.5 * (4.5^2 + 4.25)
end

@testset "Goddard, with vector fields and by components" begin
    r0, v0, m0, vmax, mf, Cd, Tmax, β, b, t0 = 1, 0, 1, 0.1, 0.6, 310, 3.5, 500, 2, 0
    F0((r, v, m)) = [v, -Cd * v^2 * exp(-β * (r - 1)) / m - 1 / r^2, 0]
    F1((r, v, m)) = [0, Tmax / m, -b * Tmax]
    vectors = @def begin
        tf ∈ R, variable
        t ∈ [t0, tf], time
        x = (r, v, m) ∈ R³, state
        u ∈ R, control
        x(t0) == [r0, v0, m0], start
        m(tf) == mf, mass
        0 ≤ u(t) ≤ 1
        r(t) ≥ r0
        0 ≤ v(t) ≤ vmax
        ẋ(t) == F0(x(t)) + u(t) * F1(x(t))
        -r(tf) → min
    end
    components = @def begin
        tf ∈ R, variable
        t ∈ [0, tf], time
        x = (r, v, m) ∈ R³, state
        u ∈ R, control
        x(0) == [r0, v0, m0], start
        m(tf) == mf, mass
        0 ≤ u(t) ≤ 1
        r(t) ≥ r0
        0 ≤ v(t) ≤ vmax
        D = Cd * v(t)^2 * exp(-β * (r(t) - 1))
        ∂(r)(t) == v(t)
        ∂(v)(t) == -D / m(t) - 1 / r(t)^2 + u(t) * Tmax / m(t)
        ∂(m)(t) == -b * Tmax * u(t)
        -r(tf) → min
    end
    x, u, tf = [1.01, 0.05, 0.8], 0.3, 0.2
    @test dyn(vectors, T, x, u, tf) ≈ dyn(components, T, x, u, tf) ≈ F0(x) + u * F1(x)
    for ocp in (vectors, components)
        @test has_free_final_time(ocp) && is_autonomous(ocp)
        @test mayer(ocp)(x, 2x, tf) == -2.02
        @test con(ocp, :start, x, 2x, tf) == x
        @test con(ocp, :mass, x, 2x, tf) == [1.6]
        @test constraint_bounds(ocp, :state_1) == ([1], [Inf])
        @test constraint_bounds(ocp, :state_2) == ([0], [0.1])
    end
end

@testset "aliases that depend on the time (quadrotor)" begin
    T1, ρ = 1, 0.1
    ocp = @def begin
        t ∈ [0, T1], time
        x ∈ R³, state
        u ∈ R², control
        x(0) == zeros(3)
        ẋ(t) == [x₂(t), u₁(t) * cos(x₃(t)), u₂(t)]
        d = sin(2π * t / T1)
        0.5∫((x₁(t) - d)^2 + x₃(t)^2 + ρ * (u₁(t)^2 + u₂(t)^2)) → min
    end
    @test is_nonautonomous(ocp)
    @test lagrange(ocp)(T, x̂, û, nothing) ≈
        0.5 * ((1 - sin(2π * T))^2 + 9 + 0.1 * (0.25 + 4))
end

# a problem with one more statement, or with another declaration, dynamics or cost
function problem(
    extra...;
    variable=nothing,
    time=:(t ∈ [0, 1], time),
    state=Meta.parse("x = (q, w) ∈ R², state"),   # not a tuple, as in a block
    control=:(u ∈ R, control),
    dynamics=[:(ẋ(t) == [w(t), u(t)])],
    cost=:(∫(u(t)^2) → min),
)
    s = Any[variable, time, state, control, dynamics..., extra..., cost]
    return Core.eval(@__MODULE__, :(@def $(Expr(:block, filter(!isnothing, s)...))))
end

@testset "issues: accepted" begin
    # 22, 71, 247: derivatives of the components, with a dot
    for d in (
        [:(ẋ₁(t) == w(t)), :(ẋ₂(t) == u(t))],
        [:(ẋ1(t) == w(t)), :(ẋ2(t) == u(t))],
        [:(q̇(t) == w(t)), :(∂(w)(t) == u(t))],
        [:(ẋ[1](t) == w(t)), :(ẋ[2](t) == u(t))],
    )
        @test dyn(problem(; dynamics=d), T, [1.0, 2.0], 3.0, nothing) == [2, 3]
    end
    # 33: the names u₁ and u1 in dimension 1
    ocp = problem(:((u₁(t) ≤ 1, up)), :((2u1(t) ≥ -1, low)))
    @test kind(ocp, :up) === :control
    @test con(ocp, :low, T, [1.0, 2.0], 3.0, nothing) == [6]
    # 240: no control
    ocp = problem(; control=nothing, dynamics=[:(ẋ(t) == -x(t))], cost=:(q(1) → min))
    @test control_dimension(ocp) == 0
    # 389: an alias made of another one, in both orders
    for a in ([:(a = b^2), :(b = q(t))], [:(b = q(t)), :(a = b^2)])
        ocp = problem(a...; dynamics=[:(ẋ(t) == [w(t), u(t) + a])])
        @test dyn(ocp, T, [3.0, 4.0], 1.0, nothing) == [4, 10]
    end
    # 402, 403: R²¹, and the name of a component above 9 with a symbolic dimension
    ocp = problem(; state=:(x ∈ R²¹, state), dynamics=[:(ẋ(t) == u(t) * x(t))])
    @test state_dimension(ocp) == 21
    many(p) = @def begin
        t ∈ [0, 1], time
        x ∈ R^p, state
        ẋ(t) == x(t)
        x₁₂(1) → min
    end
    @test mayer(many(13))(zeros(13), collect(1.0:13), nothing) == 12
    # below, `x₁₂` is a name of the user, which is not defined
    few = @test_logs (:warn, r"`x₁₂` is not a name of the problem") many(3)
    @test thrown(() -> mayer(few)(zeros(3), zeros(3), nothing)) isa UndefVarError
    # 401: the sides are exchanged when only one depends on the problem
    @test constraint_bounds(problem(:((1 ≤ q(t), c))), :c) == ([1], [Inf])
end

module OnlyImported   # 356: no name of the package is needed around the block
    using OptimalControlModels: OptimalControlModels
    ocp() = OptimalControlModels.@def begin
        t ∈ [0, 1], time
        x ∈ R, state
        u ∈ R, control
        ẋ(t) == u(t)
        ∫(u(t)^2) → min
    end
end
@testset "issue 356" begin
    @test state_dimension(OnlyImported.ocp()) == 1
end

@testset "issues: rejected, with a reason" begin
    v = :(v ∈ R, variable)
    scalar = "has length 2, and a bound has length 1"
    cases = [
        # 4: a tuple of one name in dimension 1
        "no other name than its own" =>
            () -> problem(; control=Meta.parse("u = (z,) ∈ R, control")),
        # 31: a factor of an integral that depends on the time
        "not constant" => () -> problem(; cost=:(t * ∫(u(t)^2) → min)),
        # 35: `->` for `→`
        "is a function for Julia" => () -> problem(; cost=:(1 -> max)),
        # 36: a time that is a vector
        "not a bound of the time" =>
            () -> problem(; variable=:(v ∈ R², variable), time=:(t ∈ [0, v], time)),
        # 60: Rⁿ
        "the set `Rⁿ`" => () -> problem(; state=:(x ∈ Rⁿ, state)),
        # 139: a time that is not defined
        "cannot be evaluated" => () -> problem(:(x(not_a_time) == [1, -2])),
        # 161: the control at an end point
        "evaluated at the time `t` only" => () -> problem(:(u(0) == 0)),
        # 193: a control without its time
        "used without a time" => () -> problem(; cost=:(q(1) + u → min)),
        # 343, 352, 401: both sides depend on the problem
        "both sides" => () -> problem(:(w(0) == v); variable=v),
        "both sides" => () -> problem(:(q(t) ≤ u(t))),
        "the upper bound `v`" => () -> problem(:(0 ≤ q(0) ≤ v); variable=v),
        # 353: `=` for `==`
        "an equation is written with `==`" =>
            () -> problem(; dynamics=[:(ẋ(t) = [w(t), u(t)])]),
        # 400: a scalar bound on a vector
        scalar => () -> problem(:(x(t) ≤ 1)),
        scalar => () -> problem(:(-2 ≤ x[1:2](t) ≤ 2)),
        scalar => () -> problem(:(x(0) == 0)),
        # 420: an alias defined twice
        "the alias `c` is already defined" => () -> problem(:(c = 5), :(c = 7)),
    ]
    for (reason, f) in cases
        e = thrown(f)
        @test e isa ParsingError
        e isa ParsingError && @test any(i -> occursin(reason, i.reason), e.issues)
    end
    # the form to write, made from the statement (352)
    e = thrown(() -> problem(:(q(t) ≤ u(t))))
    @test occursin("q(t) - u(t) ≤ 0", sprint(showerror, e))
    # 400: the length of a formula is known when it is evaluated
    ocp = problem(:((x(1) - x(0) ≤ 0, c)))
    e = thrown(() -> con(ocp, :c, [1.0, 2.0], [3.0, 4.0], nothing))
    @test e isa DimensionMismatch && occursin("x(1) - x(0) ≤ 0", e.msg)
end

end
