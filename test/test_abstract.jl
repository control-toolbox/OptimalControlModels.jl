# Abstract syntax: `@def`. Each block is compared with functions written by hand.
module TestAbstract

using Test
using OptimalControlModels
using OptimalControlModels: Abstract, Syntax, TestKit

# the values of the functions of a problem at given points
function path(f!, n, t, x, u, v)
    r = fill(NaN, n)
    f!(r, t, x, u, v)
    return r
end
con(ocp, label, args...) = vcat(constraint_function(ocp, label)(args...))
dyn(ocp, t, x, u, v) = path(dynamics(ocp), state_dimension(ocp), t, x, u, v)
function kind(ocp, l)
    return only(
        k for k in constraint_kinds(ocp) if
        l in reduce(vcat, row_labels(constraint_block(ocp, k)))
    )
end

# the exception thrown by a block: `@def` throws at run time, not at expansion
macro thrown(e)
    return quote
        try
            $(esc(e))
            nothing
        catch err
            err
        end
    end
end
constraint_range(ocp) = OptimalControlModels.constraint_range(constraint(ocp, :b1), 3)
macro statements(e)
    return esc(Syntax.statement_code(e, __module__, __source__))
end
thrown(f) =
    try
        f()
        nothing
    catch e
        e
    end
reasons(e) = map(i -> i.msg, e.issues)

const x̂ = [1.0, 2.0]
const ŷ = [3.0, 4.0]
alloc_path(f, r, t, x, u, v) = @allocated f(r, t, x, u, v)
# in a function, where the value is not boxed (Julia 1.10)
alloc_cost(f, a, b, c) = @allocated f(a, b, c)
alloc_cost(f, a, b, c, d) = @allocated f(a, b, c, d)

@testset "a problem with everything" begin
    ocp = @def begin
        tf ∈ R, variable
        t ∈ [0, tf], time
        x = (q, v) ∈ R², state
        u ∈ R, control
        tf ≥ 0.5
        -1 ≤ u(t) ≤ 1, u_box
        q(0) == -1, start
        x(tf) == [0, 1], (2)
        v(t)^2 + (u^2)(t) ≤ 4
        1 ≤ x₂(t)
        ẋ(t) == [v(t), u(t)]
        tf + 0.5∫(u(t)^2) → min
    end
    @test ocp isa Model
    @test is_autonomous(ocp)
    @test state_components(ocp) == ["q", "v"]
    @test initial_time(ocp) == 0 && final_time_index(ocp) == 1
    @test dyn(ocp, 0.0, x̂, 5.0, 3.0) == [2, 5]
    @test lagrange(ocp)(0.0, x̂, 5.0, 3.0) == 12.5
    @test mayer(ocp)(x̂, ŷ, 3.0) == 3
    @test criterion(ocp) === :min
    @test kind(ocp, :u_box) === :control
    @test kind(ocp, :start) === kind(ocp, :eq2) === :boundary
    @test constraint_bounds(ocp, :eq2) == ([0, 1], [0, 1])
    @test con(ocp, :eq2, x̂, ŷ, 3.0) == ŷ
    @test con(ocp, :start, x̂, ŷ, 3.0) == [1]
    @test con(ocp, :path_1, 0.0, x̂, 5.0, 3.0) == [29]
    @test constraint_bounds(ocp, :path_1) == ([-Inf], [4])
    @test constraint_bounds(ocp, :state_1) == ([1], [Inf])
    @test component_indices(constraint_block(ocp, :state)) == [2]
    # no allocation, inferred, any number type
    r = zeros(2)
    f! = dynamics(ocp)
    alloc_path(f!, r, 0.0, x̂, 5.0, 3.0)
    @test alloc_path(f!, r, 0.0, x̂, 5.0, 3.0) == 0
    @test (@inferred lagrange(ocp)(0.0f0, Float32[1, 2], 5.0f0, 3.0f0)) isa Float64   # 0.5
    @test (@inferred mayer(ocp)(big.(x̂), big.(ŷ), big(3.0))) isa BigFloat
    # extension arguments are accepted and ignored
    @test lagrange(ocp)(0.0, x̂, 5.0, 3.0, :p) == 12.5
    @test occursin("u(t)^2", sprint(show, lagrange(ocp)))
end

@testset "dynamics: at once, by component, by rows" begin
    models = [
        (@def begin
            t ∈ [0, 1], time
            x ∈ R³, state
            u ∈ R, control
            ẋ(t) == [x₂(t), x3(t), u(t)]
            ∫(u(t)^2) → min
        end),
        (@def begin
            t ∈ [0, 1], time
            x = (a, b, c) ∈ R^3, state
            u ∈ R, control
            ∂(a)(t) == b(t)
            ḃ(t) == c(t)
            derivative(x₃)(t) == u(t)
            ∫(u(t)^2) → min
        end),
        (@def begin
            t ∈ [0, 1], time
            x ∈ R³, state
            u ∈ R, control
            ∂(x[1:2:3])(t) == [x₂(t), u(t)]
            ẋ[2](t) == x[end](t)
            ∫(u(t)^2) → min
        end),
        (@def begin
            t ∈ [0, 1], time
            x ∈ R³, state
            u ∈ R, control
            ∂(x[[3, 1]])(t) == [u(t), x₂(t)]
            ẋ₂(t) == x₃(t)
            ∫(u(t)^2) → min
        end),
        (@def begin
            t ∈ [0, 1], time
            x ∈ R³, state
            u ∈ R, control
            ∂(x[1:2])(t) == x[2:3](t)
            ∂(x[3:end])(t) == [u(t)]
            ∫(u(t)^2) → min
        end),
    ]
    for ocp in models
        @test dyn(ocp, 0.0, [1.0, 2.0, 3.0], 4.0, nothing) == [2, 3, 4]
        r, x = zeros(3), [1.0, 2.0, 3.0]
        alloc_path(dynamics(ocp), r, 0.0, x, 4.0, nothing)
        @test alloc_path(dynamics(ocp), r, 0.0, x, 4.0, nothing) == 0
    end
end

@testset "dimension 1, no control" begin
    ocp = @def begin
        s ∈ [0, 1], time
        y ∈ R, state
        ẏ(s) == -y(s) + s
        y(0) == 1
        y₁(s) ≤ 2
        y(1)^2 → max
    end
    @test !has_control(ocp) && is_nonautonomous(ocp)
    @test time_name(ocp) == "s"
    @test dyn(ocp, 3.0, 2.0, nothing, nothing) == [1]
    @test mayer(ocp)(1.0, 3.0, nothing) == 9
    @test criterion(ocp) === :max
    @test kind(ocp, :state_1) === :state
end

@testset "names" begin
    # a component hides the automatic name; x42 is a name of the user
    x42 = 10.0
    n = 12
    ocp = @def begin
        t ∈ [0, 1], time
        x ∈ R^n, state
        ẋ(t) == x42 * x(t)
        x₁₂(1) + x11(1) + x42 → min
    end
    @test dyn(ocp, 0.0, ones(12), nothing, nothing) == fill(10, 12)
    @test mayer(ocp)(ones(12), collect(1.0:12), nothing) == 33
    # local names hide those of the problem; `$` gives the value of the user
    u = 7.0
    t = 5.0
    ocp = @def begin
        t ∈ [0, 1], time
        x ∈ R², state
        u ∈ R, control
        ẋ(t) == [sum(x[i](t) * u for i in 1:2, u in 1:2), $u * u(t) + $t]
        sum(abs2, x(1)) + let u = 2
            u^2
        end → min
        maximum(map(u -> u^2, x(t))) ≤ 3
    end
    @test is_autonomous(ocp)
    @test dyn(ocp, 0.0, x̂, 2.0, nothing) == [9, 19]
    @test mayer(ocp)(x̂, ŷ, nothing) == 29
    @test con(ocp, :path_1, 0.0, x̂, 2.0, nothing) == [4]
end

@testset "forms of Julia in formulas" begin
    f(x; a=1) = a * x
    a, i, t0, s = 3.0, 1, 0, (b=5.0,)
    ocp = @def begin
        v ∈ R², variable
        r ∈ [0, v[end]], time
        x ∈ R², state
        w = r
        ẋ(w) == [f(x₁(r); a), f(x₂(r); (; a=v₁)...)]
        x($t0) == [0, 0]
        x[$i](r) ≤ 1, box
        ((y, p=v₁; q=x₂(r)) -> p * y + q)(x₁(r)) ≤ 1, c1
        (; a, s.b).b + x₁(r) ≤ 1, c2
        (x[1]^2 + x[end])(r) ≤ 1, c3
        x₁(v[2]) + x₁(v[i + 1]) → min
    end
    @test dyn(ocp, 0.0, x̂, nothing, ŷ) == [3, 6]
    @test kind(ocp, :box) === :state
    @test con(ocp, :c1, 0.0, x̂, nothing, ŷ) == [5]
    @test con(ocp, :c2, 0.0, x̂, nothing, ŷ) == [6]
    @test con(ocp, :c3, 0.0, x̂, nothing, ŷ) == [3]
    @test mayer(ocp)(x̂, ŷ, ŷ) == 6
    # every local name below is also a name of the problem: `u`, `q`, `p`
    g(z) = z -> 2z
    ocp = @def begin
        t ∈ [0, 1], time
        x = (q, p) ∈ R², state
        u ∈ R, control
        ẋ(t) == [p(t), u(t)]
        q(1) → min
        sum(u * p(t) for u in 1:3 if u > 1) ≤ 1, filtered
        sum(u * q for u in 1:2 for q in 1:u) + u(t) ≤ 1, nested
        sum([u + q for (u, q) in zip(1:2, 3:4)]) + u(t) ≤ 1, pairs
        sum(Float64[u for u in 1:2]) + u(t) ≤ 1, typed
        map(((u, q)::Tuple, p...) -> u + q, [(1, 2)])[1] + u(t) ≤ 1, pattern
        (u(t) + 1)::Float64 ≤ 1, asserted
        (
            begin
                u = q(t)
                (p, q) = (u, 2)
                u + p + q
            end
        ) ≤ 1, assigned
        (
            let u, q = 4
                u = 3
                u * q
            end
        ) + u(t) ≤ 1, declared
        (u(t) > 0 && p(t) > 0 ? p(t) : -1) ≤ 1, conditional
        (g(1) ∘ abs)(q(t)) ≤ 1, composed
        (:a === :a) * u(t) ≤ 1, quoted
        length(Vector{Float64}(undef, 2)) + u(t) ≤ 1, parametric
        (:(u + q) isa Expr) * u(t) ≤ 1, expression
        (
            begin
                ∫(u(t))
            end
        ) + x₂(0) → min, replace
    end
    for (l, v) in (
        :filtered => 10,
        :nested => 12,
        :pairs => 15,
        :typed => 8,
        :pattern => 8,
        :asserted => 6,
        :assigned => 4,
        :declared => 17,
        :conditional => 2,
        :composed => 2,
        :quoted => 5,
        :parametric => 7,
        :expression => 5,
    )
        @test con(ocp, l, 0.0, x̂, 5.0, nothing) == [v]
    end
    @test mayer(ocp)(x̂, ŷ, nothing) == 2
    # the same block for any dimension, 1 included
    function chain(n)
        return @def begin
            t ∈ [0, 1], time
            x ∈ R^n, state
            v ∈ R^n, variable
            ẋ(t) == -x[1:n](t) + v[1:n]
            x[1:n](0) == ones(n), start
            x[end](t)^2 ≤ 1
            x[[true; falses(n - 1)]](1) == 0, mask
            x[1](1) + v[n] → min
        end
    end
    for n in 1:2
        z = n == 1 ? 2.0 : [2.0, 2.0]
        ocp = chain(n)
        @test dyn(ocp, 0.0, z, nothing, 3z) == fill(4, n)
        @test con(ocp, :start, z, z, z) == fill(2, n)
        @test con(ocp, :mask, z, z, z) == [2]
        @test mayer(ocp)(z, z, z) == 4
    end
end

@testset "scope of the user" begin
    # names and functions local to a function; a later change of a value is seen, `$` not
    function problem(a)
        g(x, u) = a * x + u
        return @def begin
            t ∈ [0, a], time
            x ∈ R, state
            u ∈ R, control
            ẋ(t) == g(x(t), u(t))
            x(a) → min
        end
    end
    @test dyn(problem(2.0), 0.0, 3.0, 1.0, nothing) == [7]
    @test final_time(problem(3)) == 3
    # times by value
    t0, T = 0, 2.0
    ocp = @def begin
        t ∈ [t0, T], time
        x ∈ R, state
        ẋ(t) == x(t)
        x(0) == 1
        x(2) + x(T) + x(t0 + 2) → min
    end
    @test mayer(ocp)(1.0, 5.0, nothing) == 15
    # a module that only imports the macro
    m = Module()
    Core.eval(m, :(using OptimalControlModels: @def))
    Core.eval(m, :(Any = 1; Symbol = 2))
    ocp = Core.eval(m, :(@def begin
        t ∈ [0, 1], time
        x = (a, b) ∈ R², state
        ẋ(t) == [b(t), a(t)]
        a(1) → min
    end))
    @test ocp isa Model
end

@testset "aliases and macros" begin
    ocp = @def begin
        x = (q, p) ∈ R², state
        t ∈ [0, 1], time
        u ∈ R, control
        k = 2
        e = k * q(t) + u(t)
        w = x₂
        ẇ(t) == e
        ∂(q)(t) == @. w(t) + 1
        w(0) == 0
        sum(e for i in 1:2) ≤ 1, c
        ∫(e^2) → min
    end
    @test dyn(ocp, 0.0, x̂, 5.0, nothing) == [3, 7]
    @test lagrange(ocp)(0.0, x̂, 5.0, nothing) == 49
    @test con(ocp, :c, 0.0, x̂, 5.0, nothing) == [14]
    @test con(ocp, :boundary_1, x̂, ŷ, nothing) == [2]
    # in any order, and from each other; a value of the user with the name is not read
    c = 7
    ocp = @def begin
        ẋ(t) == [a, b]
        a = c + x₁(t)
        b = a + c
        c = 3
        t ∈ [0, 1], time
        x ∈ R², state
        x₁(1) → min
    end
    @test dyn(ocp, 0.0, x̂, nothing, nothing) == [4, 7]
    e = @thrown @def begin
        t ∈ [0, 1], time
        x ∈ R², state
        a = b + 1
        b = a
        ẋ(t) == [a, b]
    end
    @test all(contains("defined from itself"), reasons(e))
    # a local name never takes the place of a name of an alias
    e = @thrown @def begin
        t ∈ [0, 1], time
        x = (q, p) ∈ R², state
        a = q(t)
        ẋ(t) == [p(t), sum(a for q in 1:2)]
        q(1) → min
    end
    @test occursin("local name", only(reasons(e)))
end

@testset "cost" begin
    f(e) = e
    ocp = @def begin
        v = (tf, λ) ∈ R², variable
        t ∈ [0, tf], time
        x ∈ R, state
        u ∈ R, control
        ẋ(t) == u(t)
        (tf - 1) + x(tf) - (λ * ∫(u(t)^2) / 2 - ∫(t * x(t))) + 1 → min
    end
    @test !is_autonomous(ocp)
    @test mayer(ocp)(1.0, 2.0, [5.0, 6.0]) == 7
    @test lagrange(ocp)(3.0, 2.0, 4.0, [5.0, 6.0]) == -6 * 16 / 2 + 3 * 2
    ocp = @def begin
        t ∈ [0, 1], time
        x ∈ R, state
        ẋ(t) == x(t)
        -integral(x(t)) => max
    end
    @test !has_mayer_cost(ocp) && lagrange(ocp)(0.0, 2.0, nothing, nothing) == -2
end

@testset "constraints: kinds" begin
    lo = [0, 1]
    ocp = @def begin
        v = (a, b) ∈ R², variable
        t ∈ [0, 1], time
        x ∈ R³, state
        u ∈ R², control
        ẋ(t) == [u₁(t), u₂(t), a]
        x₁(1) → min
        x[[3, 1]](t) ≥ lo, b1
        lo ≤ u(t) ≤ [2, 3], b2
        a ≤ 1, b3
        v[2:2] ≥ [1], b4
        a + b ≤ 1, n1
        x[1:2](0) - x[2:3](1) == lo, n2
        u(t) + lo ≥ [0, 0], n3
        [x₁(t), a] ≤ [1, 2], n4
        2 ≥ x₁(0)^2 ≥ 1, n5
        x₁(t) * t ≤ 1, n6
    end
    ks = [
        :b1 => :state,
        :b2 => :control,
        :b3 => :variable,
        :b4 => :variable,
        :n1 => :boundary,
        :n2 => :boundary,
        :n3 => :path,
        :n4 => :path,
        :n5 => :boundary,
        :n6 => :path,
    ]
    @test constraint_labels(ocp) == first.(ks)
    @test all(kind(ocp, l) === k for (l, k) in ks)
    @test constraint_range(ocp) == [3, 1]
    @test con(ocp, :b1, 0.0, [7.0, 8, 9], x̂, ŷ) == [9, 7]
    @test constraint_bounds(ocp, :n5) == ([1], [2])
    @test con(ocp, :n2, [1.0, 2, 3], [4.0, 5, 6], x̂) == [-4, -4]
    @test con(ocp, :n4, 0.0, [9.0, 2, 3], x̂, ŷ) == [9, 3]
    @test is_nonautonomous(ocp)
end

# a valid beginning, so that one statement at a time is wrong
macro wrong(e)
    b = quote
        v = (tf, λ) ∈ R², variable
        t ∈ [0, tf], time
        x = (q, p) ∈ R², state
        u ∈ R, control
        $e
    end
    return esc(:(TestAbstract.@thrown OptimalControlModels.@def $b))
end

@testset "errors" begin
    cases = [
        "without a time" => @wrong(ẋ(t) == [p, u(t)]),
        "evaluated at the time `t` only" => @wrong(u(0) == 1),
        "at the initial time or at the final time" => @wrong(q(0.5) == 1),
        "at the initial time or at the final time" => @wrong(q(tf / 2) == 1),
        "at the initial time or at the final time" => @wrong(sum(q(s) for s in 0:1) == 1),
        # a component of the variable that is not a time, and the whole variable
        "at the initial time or at the final time" => @wrong(q(λ) == 1),
        "at the initial time or at the final time" => @wrong(q(v) == 1),
        "outside the components" => @wrong(x[3](0) == 0),
        "selects no component" => @wrong(x[2:1](0) == 0),
        "a mask of length 1" => @wrong(x[[true]](0) == 0),
        "`y` is not the state" => @wrong(ẏ(t) == x(t)),
        "several expressions" => @wrong(begin
            q(0)
            +∫(u(t))
        end → min),
        "not a set of components" => @wrong(x[1.5](0) == 0),
        "the derivative is that of the state" => @wrong(∂(q + p)(t) == 0),
        "`f(a)` is not understood as a local name" => @wrong((
            let f(a) = a
                f(1)
            end
        ) ≤ 1),
        "a function cannot be defined" => @wrong((f(a) = a; f(q(t))) ≤ 1),
        "not a bound of the time" => @wrong((t ∈ [0, 2tf], time, replace)),
        "not a label nor the name" => @wrong(("a", remove)),
        "both sides" => @wrong(q(t) ≤ u(t)),
        "no name of the problem" => @wrong(1 ≤ 2),
        "mixes" => @wrong(q(0) + q(t) ≤ 1),
        "mixes" => @wrong(q(0) + t ≤ 1),
        "time only" => @wrong(t ≤ 1),
        "on the time and on the variable only" => @wrong(tf * t ≤ 1),
        # not the suggestion to write `t - tf ≤ 0`, which is refused too
        "`t ≤ tf` depends on the time and on the variable only" => @wrong(t ≤ tf),
        "`t ≤ tf` depends on the time and on the variable only" => @wrong(0 ≤ t ≤ tf),
        "`tf ≤ t` depends on the time and on the variable only" => @wrong(tf ≤ t ≤ 1),
        "`t == tf` depends on the time and on the variable only" => @wrong(t == tf),
        "`t ≤ 2t` depends on the time only" => @wrong(t ≤ 2t),
        # each half of a double inequality
        "`t ≤ tf` depends on the time" => @wrong(q(t) ≤ t ≤ tf),
        "`tf ≤ t` depends on the time" => @wrong(λ ≤ tf ≤ t),
        "`0 ≤ t` depends on the time only" => @wrong(0 ≤ t ≤ q(t)),
        # a wrong name instead of that of the state
        "`y` is not defined" => @wrong(y(t) ≤ 1),
        "`y` is not defined" => @wrong(0 ≤ y(t) ≤ 1),
        "`y` is not defined" => @wrong(y(t) ≤ tf),
        "`y` is not defined" => @wrong(0 ≤ y(t) ≤ tf),
        "`y` is not defined" => @wrong(y(0) ≤ 1),
        "`y` is not defined" => @wrong(0 ≤ y(0) ≤ tf),
        "a bound depends on the problem, and `y` is not defined" =>
            @wrong(0 ≤ q(t) + y(t) ≤ tf),
        "length 2" => @wrong(x(0) == 0),
        "length 2" => @wrong(x(t) ≤ 0),
        "length 3" => @wrong(ẋ(t) == [1, 2, 3]),
        "length 2" => @wrong(∂(q)(t) == x(t)),
        "initial or final" => @wrong(ẋ(t) == x(0)),
        "cannot have a label" => @wrong((ẋ(t) == x(t), dyn)),
        "cannot have a label" => @wrong((∂(x)(t) == x(t), dyn)),
        "cannot have a label" => @wrong((q(0) → min, cost)),
        "not the derivative" => @wrong(∂(u)(t) == 1),
        "not the derivative" => @wrong(∂(x)(0) == x(0)),
        "left-hand side" => @wrong(∂(q)(t) ≤ 1),
        "defines an alias" => @wrong(ẋ(t) = x(t)),
        "does not depend on the time" => @wrong(λ(t) ≤ 1),
        "outside an integral" => @wrong(q(t) → min),
        "outside an integral" => @wrong(t + ∫(q(t)) → min),
        "initial or final" => @wrong(∫(q(0)) → min),
        "not constant" => @wrong(q(tf) * ∫(u(t)) → min),
        "not constant" => @wrong(t * ∫(u(t)) → min),
        "not a scalar" => @wrong([1, 2] → min),
        "product of integrals" => @wrong(∫(u(t)) * ∫(u(t)) → min),
        "inside an integral" => @wrong(∫(∫(u(t))) → min),
        "only be a term of the cost" => @wrong(∫(u(t)) ≤ 1),
        "only be a term of the cost" => @wrong(sqrt(∫(u(t))) → min),
        "`min` or `max`" => @wrong(q(0) → inf),
        "not a constraint" => @wrong(q(t) < 1),
        "do not go together" => @wrong(0 ≤ q(t) ≥ 1),
        "depends on the problem" => @wrong(λ ≤ q(t) ≤ 1),
        "cannot be evaluated: UndefVarError" => @wrong(q(t) ≤ not_defined),
        "not understood" => @wrong(q(t)),
        "not a label" => @wrong((q(t) ≤ 1, "a")),
        "too many words" => @wrong((q(t) ≤ 1, a, b)),
        "given by its label" => @wrong((q(t) ≤ 1, replace)),
        "parameters" => @wrong((m ∈ R, parameter)),
        "unknown role" => @wrong((m ∈ R, stat)),
        "role is missing" => @wrong(m ∈ R),
        "an assignment is not a value" => @wrong(q(t) + (a = 1) ≤ 1),
        "form of Julia" => @wrong((
            while true
            end
        ) ≤ 1),
    ]
    for (part, e) in cases
        @test e isa ParsingError
        e isa ParsingError || continue
        @test length(e.issues) == 1
        @test occursin(part, e.issues[1].msg)
        @test occursin("test_abstract.jl", e.issues[1].context)
    end
end

@testset "a formula followed by parentheses is not a product" begin
    K = 10.0
    e = @thrown @def begin
        v = (t0, tf) ∈ R², variable
        t ∈ [t0, tf], time
        x ∈ R², state
        u ∈ R, control
        e = x₁(t)^2
        ẋ(t) == [x₁(t)(1 - x₁(t) / K), u(t)]
        (x₁(t) + 1)(x₂(t) - 1) ≤ 1
        e(t0) ≤ 1
        (x₁(t0) + x₂(t0))(tf) ≤ 1
        (2tf)(t) ≤ 1
        (tf - t0)(1 + x₁(tf)^2) → min
    end
    @test e isa ParsingError && length(e.issues) == 6
    @test all(r -> occursin("is read as its time", r), reasons(e))
    @test count(r -> occursin("is not the time", r), reasons(e)) == 3
    @test count(r -> occursin("already at another time", r), reasons(e)) == 2
    @test count(r -> occursin("no state nor control", r), reasons(e)) == 1
    @test occursin("write `*` before `(1 - x₁(t) / K)`", e.issues[1].suggestion)

    # a formula at a time, the same time possibly given twice
    ocp = @def begin
        tf ∈ R, variable
        t ∈ [0, tf], time
        x ∈ R², state
        u ∈ R, control
        e = x₁(t)^2
        e(t) ≤ 1, twice
        (x₁ + t * u)(t) ≤ 1, now
        (x₁^2 + tf)(tf) ≤ 1, final
        d = x₁ - x₁(0)
        d(tf) ≤ 1, increase
        ẋ(t) == [x₁(t) * (1 - x₁(t) / K), u(t)]
        tf → min
    end
    @test con(ocp, :twice, 0.5, [3.0, 4.0], 2.0, 7.0) == [9.0]
    @test con(ocp, :now, 0.5, [3.0, 4.0], 2.0, 7.0) == [4.0]
    @test con(ocp, :final, [1.0, 2.0], [3.0, 4.0], 7.0) == [16.0]
    @test con(ocp, :increase, [1.0, 2.0], [3.0, 4.0], 7.0) == [2.0]
    @test dyn(ocp, 0.0, [5.0, 0.0], 0.0, 1.0) == [2.5, 0.0]
end

@testset "operators without a quantum state" begin
    M, operator = 2.0, 3.0
    e = @thrown @def begin
        t ∈ [0, 1], time
        x ∈ R, state
        a = M, operator
        b = M, operators, replace
        (c, d) = M, operators
        c = (M, operator)
        f = M, operator, remove
        g = M, operator, label
        ẋ(t) == x(t)
    end
    @test e isa ParsingError && length(e.issues) == 6
    @test all(occursin("operator", r) for r in reasons(e))
    @test occursin("no quantum state", reasons(e)[1])
    @test occursin("`\$operator`", e.issues[1].suggestion)
    @test occursin("`\$operators`", e.issues[2].suggestion)
    # ordinary names elsewhere: a value, a label, the first element
    ocp = @def begin
        t ∈ [0, 1], time
        x ∈ R, state
        a = operator
        b = (M, $operator)
        c = (operator, M)
        x(0) == 1, operator
        x(1) ≤ 2, operators
        ẋ(t) == a * x(t) + b[2] + c[1]
        x(1) → min
    end
    @test dyn(ocp, 0.0, 1.0, nothing, nothing) == [9]
    @test constraint_labels(ocp) == [:operator, :operators]
    e = @thrown @update ocp a = M, operator
    @test e isa ParsingError && occursin("no quantum state", only(reasons(e)))
end

@testset "no mark after an alias" begin
    M = 2.0
    e = @thrown @def begin
        t ∈ [0, 1], time
        x ∈ R, state
        a = M, replace
        b = (M, remove)
        (c, d) = M, 1, replace
        f = M, replace, label
        ẋ(t) == x(t)
    end
    @test e isa ParsingError && length(e.issues) == 4
    @test all(occursin("an alias cannot be followed by", r) for r in reasons(e))
    @test occursin("remove `replace`", e.issues[1].suggestion)
    @test occursin("with `==`", e.issues[1].suggestion)
    # the functions of Julia with these names can be used elsewhere
    ocp = @def begin
        t ∈ [0, 1], time
        x ∈ R, state
        a = (M, $replace)
        b = replace([1, 2], 1 => 3)
        c = (replace, M)
        ẋ(t) == a[1] * x(t) + b[1] + c[2]
        x(1) → min
    end
    @test dyn(ocp, 0.0, 1.0, nothing, nothing) == [7]
    for e in (@thrown(@update ocp a = M, replace), @thrown(@update ocp a = M, remove))
        @test e isa ParsingError && occursin("local to its block", only(reasons(e)))
    end
end

@testset "an alias does not hide a name of the problem" begin
    for (name, e) in (
        "`tf` is the variable" => @thrown(@def begin
            tf ∈ R, variable
            t ∈ [0, tf], time
            x ∈ R², state
            tf = 2
            ẋ(t) == [x₂(t), 0]
            tf → min
        end),
        "`q` is a component of the state" => @thrown(@def begin
            t ∈ [0, 1], time
            x = (q, p) ∈ R², state
            q = x₂
            q(0) == 7
            ẋ(t) == [p(t), 0]
            q(1) → min
        end),
        "`t` is the time" => @thrown(@def begin
            t ∈ [0, 1], time
            x ∈ R, state
            t = 3
            ẋ(t) == x(t)
            x(1) → min
        end),
    )
        @test e isa ParsingError
        @test occursin(name, only(e.issues).msg)
        @test occursin("`==`", only(e.issues).suggestion)
    end
    # also the names of the model that is updated
    ocp = @def begin
        t ∈ [0, 1], time
        x ∈ R², state
        ẋ(t) == [x₂(t), 0]
        x₁(1) → min
    end
    e = @thrown @update ocp begin
        x₁ = x₂
        x₁(t) ≤ 1
    end
    @test e isa ParsingError &&
        occursin("`x₁` is a component of the state", e.issues[1].msg)
    # an alias is not a statement
    e = @thrown @def begin
        t ∈ [0, 1], time
        x ∈ R, state
        c = (x(0) == 1)
        c
        ẋ(t) == x(t)
        x(1) → min
    end
    @test e isa ParsingError && occursin("`c` is an alias", only(e.issues).msg)
end

@testset "interpolations are values, not words" begin
    w = :mylabel
    for e in (
        @thrown(@def begin
            t ∈ [0, 1], time
            x ∈ R, state
            x(0) == 1, $w
            ẋ(t) == x(t)
            x(1) → min
        end),
        @thrown(@def begin
            t ∈ [0, 1], time
            x ∈ R, state
            ẋ(t) == x(t)
            x(1) → $w
        end),
        @thrown(@def $w ∈ R, state),
        @thrown(@def x = ($w, b) ∈ R², state),
        @thrown(@def x ∈ R, $w),
        @thrown(@def $w, remove),
        @thrown(@def $w = 2),
    )
        @test e isa ParsingError
        @test occursin("cannot be the interpolation `\$w`", only(e.issues).msg)
        @test !occursin("##", sprint(showerror, e))
    end
end

@testset "only the slices of the problem are views" begin
    A = [3.0 1.0; 4.0 2.0]
    first_vector(y::Vector{Float64}) = (y .*= 2; y[1])
    ocp = @def begin
        t ∈ [0, 1], time
        x ∈ R³, state
        u ∈ R, control
        ẋ(t) == [first_vector(A[1:2, 1]), maximum(x(t)[[3, 1]]), u(t)[end]]
        sum(x(t)[2:end]) + sum(x[begin:2](t)) + x(t)[1:3][end] ≤ 1, c
        ∫(u(t)^2) → min
    end
    @test dyn(ocp, 0.0, [5.0, 6.0, 7.0], 2.0, nothing) == [6.0, 7.0, 2.0]
    @test A == [3.0 1.0; 4.0 2.0]
    # an `if` of the user is not the choice made for a name
    ocp2 = @update ocp (
        if A[1] > 0
            A
        end
    )[2] * x₁(t) ≤ 1, d
    @test con(ocp2, :d, 0.0, [5.0, 6.0, 7.0], 2.0, nothing) == [20.0]
    @test con(ocp, :c, 0.0, [5.0, 6.0, 7.0], 2.0, nothing) == [31.0]
    f! = OptimalControlModels.block_function(path_constraints_nl(ocp))
    r, x = zeros(1), [5.0, 6.0, 7.0]
    alloc_path(f!, r, 0.0, x, 2.0, nothing)
    @test alloc_path(f!, r, 0.0, x, 2.0, nothing) == 0
end

@testset "replace and remove in a block" begin
    pre = PreModel()
    constraint!(pre, :boundary; f=(r, x0, xf, v) -> (r[1]=0; nothing), ub=1, label=:c)
    constraint!(pre, :boundary; f=(r, x0, xf, v) -> (r[1]=0; nothing), ub=1, label=:d)
    stmts = @statements begin
        c, remove
        t ∈ [0, 1], time
        x ∈ R, state
        x(0) == 2, d, replace
    end
    Abstract.apply!(pre, stmts)
    @test constraint_labels(pre) == [:d] && constraint(pre, :d).lb == [2]
    Abstract.apply!(pre, @statements((x(t) ≤ 3, d, replace)))       # another kind
    @test OptimalControlModels.declaration_kind(constraint(pre, :d)) isa
        OptimalControlModels.StateBox
    Abstract.apply!(pre, @statements begin
        u ∈ R, control
        w ∈ R, variable
    end)
    Abstract.apply!(pre, @statements((u, remove)))
    Abstract.apply!(pre, @statements((w, remove)))
    @test isnothing(control(pre)) && isnothing(variable(pre))
    @test thrown(() -> Abstract.apply!(pre, @statements((x, remove)))) isa ParsingError
    control!(pre, 1, "d")
    @test thrown(() -> Abstract.apply!(pre, @statements((d, remove)))) isa ParsingError
end

@testset "suggestions" begin
    # the time is not declared yet
    pre = PreModel()
    state!(pre, 1)
    e = thrown(() -> Abstract.apply!(pre, @statements(x == 1)))
    @test startswith(e.issues[1].suggestion, "write `x(t)`")
    for (e, s) in (
        @wrong(q(t) ≤ u(t)) => "write `q(t) - u(t) ≤ 0`",
        @wrong(q(t) == u(t) + 1) => "write `q(t) - (u(t) + 1) == 0`",
        @wrong(0 ≤ q(0) ≤ tf) => "write two constraints, one of them `q(0) - tf ≤ 0`",
        @wrong(tf ≤ q(0) ≤ 1) => "write two constraints, one of them `tf - q(0) ≤ 0`",
        @wrong(y(t) ≤ 1) => "check the name `y`",
        @wrong(0 ≤ y(t) ≤ tf) => "check the name `y`",
        @wrong(sum(q * t for q in 1:2) ≤ tf) => "`q` is a local name here, not the one of the problem: rename it",
        @wrong(tf ≤ sum(q * t for q in 1:2)) => "`q` is a local name here, not the one of the problem: rename it",
        @wrong(u(0) ≤ 1) => "write `u(t)`",
        @wrong(u[1](0) ≤ 1) => "evaluate it at `t`",
        @wrong(q(0) == q(tf) .+ 1) => "write `q(0) - (q(tf) .+ 1) == 0`",
        @wrong(q(0) == 2 * q(tf)) => "write `q(0) - 2 * q(tf) == 0`",
        @wrong(x(0) == x(tf)) => "write `x(0) - x(tf) == zeros(2)`",
        @wrong(x(0) == x(tf) .+ 1) => "write `x(0) - (x(tf) .+ 1) == zeros(2)`",
        @wrong(0 ≤ u(t) ≤ q(0)) => "a constraint cannot relate the current time to the initial or final time",
        @wrong(tf ≤ q(t) ≤ q(0)) => "a constraint cannot relate the current time to the initial or final time",
        @wrong(q(0) ≤ q(t) ≤ tf) => "a constraint cannot relate the current time to the initial or final time",
        @wrong(u(t) ≤ q(0)) => "a constraint cannot relate the current time to the initial or final time",
    )
        @test e isa ParsingError && e.issues[1].suggestion == s
    end
end

# the names of the package are not looked up where the macro is used
module Hidden
    using OptimalControlModels: @def, @update
    const OptimalControlModels, Syntax, Abstract, Base, build = 1, 2, 3, 4, 5
    const ocp = @def begin
        t ∈ [0, 1], time
        x ∈ R, state
        ẋ(t) == -x(t)
        x(1)^2 → min
    end
    const new = @update ocp x(0) == 1
end

@testset "hygiene" begin
    @test Hidden.ocp isa Model && Hidden.new isa Model
    @test dyn(Hidden.ocp, 0.0, 2.0, nothing, nothing) == [-2]
end

@testset "errors in declarations" begin
    e = @thrown @def begin
        t ∈ [0, 1], time
        x ∈ Rⁿ, state
        ẋ(t) == x(t)        # not reported: x is not known
        a = 1
        a = 2
    end
    @test length(e.issues) == 2
    @test occursin("Rⁿ", e.issues[1].msg) && occursin("already defined", e.issues[2].msg)
    e = @thrown @def begin
        t ∈ [0, s], time
        x = (a, b, c) ∈ R², state
        u = (z,) ∈ R, control
        v ∈ 3, variable
    end
    @test length(e.issues) ≥ 3
    # one exception of a setter keeps its type
    e = @thrown @def begin
        t ∈ [1, 0], time
        x ∈ R, state
        ẋ(t) == x(t)
    end
    @test e isa IncorrectArgument && occursin("t ∈ [1, 0], time", e.context)
    e = @thrown @def begin
        t ∈ [0, 1], time
        x ∈ R, state
        x(t) ≤ 1, c
        x(t) ≥ 0, c
        ẋ(t) == x(t)
        x(1) → min
    end
    @test e isa PreconditionError && occursin("test_abstract.jl", e.context)
    # nothing for the cost or the dynamics: `build` says it
    e = @thrown @def begin
        t ∈ [0, 1], time
        x ∈ R, state
    end
    @test e isa InconsistentModel
    @test occursin("1. ", sprint(showerror, @wrong(u(0) == 1)))
end

module UserNames
    integral(f, a, b) = 42.0
    const scale, real_dim, T3 = 3.0, 2.0, 0.1 * 3
end

@testset "reasons and suggestions for likely slips" begin
    for (e, reason, suggestion) in (
        # derivatives
        (@wrong([p(t), u(t)] == ẋ(t)), "on the right", "write `ẋ(t) == …`"),
        (@wrong(u(t) == q̇(t)), "on the right", "write `∂(q)(t) == …`"),
        (@wrong(u(t) == ∂(q)(t)), "left-hand side", ""),
        (@wrong(x'(t) == [p(t), u(t)]), "not how the dynamics", "write `ẋ(t) == …`"),
        (@wrong(ẍ(t) == [p(t), u(t)]), "not how the dynamics", "write `ẋ(t) == …`"),
        (@wrong(∂x(t) == [p(t), u(t)]), "not how the dynamics", "write `ẋ(t) == …`"),
        (@wrong(ẋ == [p(t), u(t)]), "not how the dynamics", "write `ẋ(t) == …`"),
        (@wrong(ẋ=[p(t), u(t)]), "`=` defines an alias", "write `ẋ(t) == …`"),
        (@wrong(ẋ(t) == 0), "length 1", ""),
        # constraints
        (@wrong(u(t) ∈ [-1, 1]), "`∈` declares", "write `-1 ≤ u(t) ≤ 1`"),
        (@wrong((q(t) ∈ [0, 1], c)), "`∈` declares", "write `0 ≤ q(t) ≤ 1`"),
        (@wrong(s ∈ [0, 1]), "role is missing", "write `s ∈ [0, 1], time`"),
        (@wrong(0 ≤ q(t) ≤ p(t) ≤ 1), "at most two relations", "several constraints"),
        (@wrong(x(t) .≤ [1, 2]), "has no dot", "each component"),
        (@wrong(q(t) < 1), "not strict", "use `≤`"),
        (@wrong(q(0.3) == 1), "at the initial time", "they are `0.0` and `tf`"),
        (@wrong(sum(q(t) for q in 1:2) ≤ 1), "time only", "`q` is a local name"),
        (@wrong(q(t) == not_defined(t)), "`not_defined` is not defined", "check the name"),
        (@wrong((q(t) ≤ 1, -1)), "not a label", "not negative"),
        # values
        (@wrong(q(t) ≤ sin), "not a number", ""),
        (@wrong(x(0) == missing), "not a number", ""),
        (@wrong((y ∈ R^2.0, variable, replace)), "not an integer", ""),
        # indices
        (@wrong(x[3](t) + 0 ≤ 1), "outside the components 1:2", ""),
        (@wrong(x[1, 2](t) ≤ 1), "has one index", ""),
        # cost
        (@wrong(tf -> min), "is a function for Julia", "write `→`"),
        (@wrong(1 / 2∫(u(t)^2) → min), "term of the cost", "0.5∫"),
        (@wrong(integral(sin, 0, 1) * q(tf) → min), "one argument", "`\$integral(…)`"),
        (@wrong(q(t) ≤ derivative(sin, 0)), "left-hand side", "`\$derivative(…)`"),
        # macros
        (@wrong(@not_a_macro(q(t)) ≤ 1), "`@not_a_macro` cannot be expanded", ""),
        (@wrong(@inbounds(x(t)[2]) ≤ 1), "`@inbounds` is not understood", "remove it"),
        (@wrong(0 < q(t) < 1), "not strict", "use `≤`"),
        (@wrong(0 .≤ x(t) .≤ 1), "has no dot", "each component"),
    )
        @test e isa ParsingError
        e isa ParsingError || continue
        @test length(e.issues) == 1
        @test occursin(reason, e.issues[1].msg)
        @test occursin(suggestion, something(e.issues[1].suggestion, ""))
        @test occursin("test_abstract.jl", e.issues[1].context)
    end
    # a second declaration: the word of the syntax, not the keyword of the setter
    e = @wrong((x ∈ R², state))
    @test e isa PreconditionError && occursin("`, replace`", e.suggestion)
    # an empty block
    e = @thrown @def begin end
    @test e isa InconsistentModel && length(e.issues) == 4
    @test !any(i -> occursin("!", i.suggestion), e.issues)
end

@testset "what looks like a slip and is not" begin
    # an empty slice, a generator, `$` in `@.`, also for a name of the problem
    n, x = 1, 10.0
    ocp = @def begin
        t ∈ [0, 1], time
        x ∈ R^n, state
        u ∈ R, control
        ẋ(t) == [x[2:end](t); u(t)]
        (@. $x * x(t) + $n) ≤ 1, c
        x(1) → min
    end
    @test dyn(ocp, 0.0, 2.0, 3.0, nothing) == [3]
    @test constraint_function(ocp, :c)(0.0, 2.0, 3.0, nothing) == 21
    # values of the user with the name of a derivative
    q̇ = 3.0
    ocp = @def begin
        t ∈ [0, 1], time
        x = (q, w) ∈ R², state
        ẋ(t) == (i * q(t) for i in 1:2)
        w(0) == q̇, c
        q(1) → min
    end
    @test dyn(ocp, 0.0, [2.0, 1.0], nothing, nothing) == [2, 4]
    @test constraint_bounds(ocp, :c) == ([3.0], [3.0])
    # an alias with the name of a derivative, when the dynamics is known
    new = @update ocp begin
        ẋ = w(t)^2
        ẋ + q(t) ≤ 1, d
    end
    @test constraint_function(new, :d)(0.0, [2.0, 3.0], nothing, nothing) == 11
    # rows that are missing, and a cost with `->` beside an alias
    e = @thrown @def begin
        t ∈ [0, 1], time
        x ∈ R², state
        ẋ₁(t) == x₂(t)
        x₁(1) → min
    end
    @test occursin("∂(x[i])(t)", only(e.issues).suggestion)
    e = @thrown @def begin
        t ∈ [0, 1], time
        x ∈ R², state
        q = x₁
        ẋ(t) == x(t)
        q(1) -> min
    end
    @test occursin("write `→`", only(e.issues).suggestion)
end

@testset "variables outside the block as times" begin
    t, T = 1.0, 1
    e = @thrown @def begin
        s ∈ [0, 1], time
        x ∈ R², state
        x₁(t) ≤ 1
        (x₁ + x₂)(t) ≤ 1
        ẋ(s) == x(s)
        x₁(1) → min
    end
    @test length(e.issues) == 2
    for i in e.issues
        @test occursin("`t` is a variable outside the block", i.msg)
        @test occursin(
            r"write `x₁\(s\)` for the current time, or `x₁\(\$t\)`", i.suggestion
        )
    end
    # an alias, an interpolation, a name of the declaration, also in an update
    ocp = @def begin
        r = 1
        s ∈ [0, T], time
        x ∈ R², state
        x₁(r) == 1, a
        x₁($t) + x₂(2T - 1) ≤ 1, b
        ẋ(s) == x(s)
        x₁(sqrt(1)) → min
    end
    @test constraint_function(ocp, :a)([0.0, 0.0], [3.0, 4.0], nothing) == 3
    @test constraint_function(ocp, :b)([0.0, 0.0], [3.0, 4.0], nothing) == 7
    new = @update ocp x₂(T) ≤ 1, c
    @test constraint_function(new, :c)([0.0, 0.0], [3.0, 4.0], nothing) == 4
    @test (@thrown @update ocp x₂(t) ≤ 1, c) isa ParsingError
    @test (@thrown @update ocp x₂(true) ≤ 1, c) isa ParsingError
    # the last declaration holds, interpolated or not; keywords and types are not variables
    ocp = @def begin
        s ∈ [0, 2], time
        s ∈ [0, $T], time, replace
        x ∈ R², state
        u ∈ R, control
        x₁(T) + x₂(round(T; digits=2)) + x₁(zero(Float64)) ≤ 1, a
        ẋ(s) == x(s)
        x₁(1) → min
    end
    @test constraint_function(ocp, :a)([1.0, 0.0], [3.0, 4.0], nothing) == 8
    # suggestions that can be followed
    e = @thrown @update ocp u(t) ≤ 1
    @test only(e.issues).suggestion == "write `u(s)`"
    e = @thrown @update ocp ẋ(t) == x(s), replace
    @test occursin("at the current time", only(e.issues).msg)
    e = @thrown @update ocp (x₁(0) + x₂(0))(t) ≤ 1
    @test occursin("write `*`", only(e.issues).suggestion)
    # without `T` in the new declaration, `x₁(T)` could not be read again
    @test OptimalControlModels.has_complete_definition(ocp)
    new = @update ocp s ∈ [0, 1], time, replace
    @test !OptimalControlModels.has_complete_definition(new)
    @test constraint_function(new, :a)([1.0, 0.0], [3.0, 4.0], nothing) == 8
    # the time of the functional API is not a statement
    pre = PreModel()
    time!(pre; t0=0, tf=T)
    state!(pre, 2)
    @test (@thrown @update! pre x₁(T) ≤ 1) isa ParsingError
    @update! pre x₁($T) ≤ 1
    @test length(constraint_labels(pre)) == 1
end

@testset "wrong number of arguments of the macros" begin
    for (e, s) in (
        (@thrown @def ocp begin
            x ∈ R, state
        end) => "write `ocp = @def begin … end`",
        (@thrown @def begin
            x ∈ R, state
        end true) => "write `@def begin … end`",
        (@thrown @update ocp) => "write `@update ocp begin … end`",
        (@thrown @update! pre) => "write `@update! pre begin … end`",
    )
        @test e isa ParsingError && e.issues[1].suggestion == s
        @test occursin("test_abstract.jl", e.issues[1].context)
    end
end

@testset "names that are not defined" begin
    make() = @def begin
        t ∈ [0, 1], time
        x ∈ ℝ², state
        ẋ(t) == [x_2(t), 0]
        x₁(1) → min
    end
    @test (@test_logs (:warn, r"`x_2` is not a name of the problem") make()) isa Model
    # a function can be defined after the block
    function later()
        ocp = @def begin
            t ∈ [0, 1], time
            x ∈ R, state
            u ∈ R, control
            ẋ(t) == g(x(t), u(t))
            h(x(1)) → min
        end
        g(x, u) = x + u
        h(x) = 2x
        return ocp
    end
    ocp = @test_logs later()
    @test dyn(ocp, 0.0, 1.0, 2.0, nothing) == [3] && mayer(ocp)(0.0, 1.0, nothing) == 2
    # nothing for names that are defined, for local names, nor for those of the problem
    ocp = @test_logs @def begin
        t ∈ [0, 1], time
        x ∈ ℝ^2, state
        ẋ(t) == [sum(k * x₂(t) for k in 1:2), UserNames.scale]
        ((y; p=2) -> p * y)(x₁(t)) ≤ 1, c
        $(UserNames.integral)(sin, 0, 1) * x₁(1) → min
    end
    @test dyn(ocp, 0.0, [1.0, 2.0], nothing, nothing) == [6, 3]
    @test constraint_function(ocp, :c)(0.0, [3.0, 0.0], nothing, nothing) == 6
    @test mayer(ocp)([0.0, 0.0], [2.0, 0.0], nothing) == 84
end

@testset "errors when a function is called" begin
    ocp = @def begin
        t ∈ [0, 1], time
        x ∈ R², state
        ẋ(t) == [x₂(t) 0]
        error("here") + x₁(t) ≤ 1, c
        x₁(1) → min
    end
    line = @__LINE__() - 3
    e = thrown(() -> dyn(ocp, 0.0, [1.0, 2.0], nothing, nothing))
    @test e isa DimensionMismatch && occursin("1×2 array", e.msg)
    # the stack trace has the line of the statement
    frames = try
        constraint_function(ocp, :c)(0.0, [1.0, 2.0], nothing, nothing)
    catch
        stacktrace(catch_backtrace())
    end
    here = f -> f.line == line && endswith(string(f.file), "test_abstract.jl")
    @test any(here, frames)
end

alloc_endpoint(g, r, x0, xf, v) = @allocated g(r, x0, xf, v)
alloc_value(f, args::Vararg{Any,N}) where {N} = @allocated f(args...)

# a scalar that is not a `Number`, with no more than the operations of the problem below
struct Pair2
    a::Float64
    b::Float64
end
Base.:+(p::Pair2, q::Pair2) = Pair2(p.a + q.a, p.b + q.b)
Base.:*(c::Real, p::Pair2) = Pair2(c * p.a, c * p.b)
# a collection that is not an array, with a length
struct Countdown
    n::Int
end
Base.length(c::Countdown) = c.n
Base.iterate(c::Countdown, k=c.n) = k == 0 ? nothing : (k, k - 1)
Base.Broadcast.broadcastable(c::Countdown) = collect(c)

@testset "values that are scalars without being numbers" begin
    ocp = @def begin
        t ∈ [0, 1], time
        x ∈ R², state
        u ∈ R, control
        ∂(x₁)(t) == 2x₂(t)
        ∂(x₂)(t) == x₁(t) + u(t)
        x₁(t) + 3u(t) ≤ 1, one
        [x₁(t) + u(t), x₂(t) + u(t)] ≤ [1, 1], two
        x₁(0) + x₁(1) == 0, ends
        x₂(1) → min
    end
    x, u = [Pair2(1, 2), Pair2(3, 4)], Pair2(5, 6)
    r = Vector{Pair2}(undef, 2)
    f! = dynamics(ocp)
    f!(r, 0.0, x, u, nothing)
    @test r == [Pair2(6, 8), Pair2(6, 8)]
    @test alloc_path(f!, r, 0.0, x, u, nothing) == 0
    q = Vector{Pair2}(undef, 1)
    g! = constraint(ocp, :one).f
    g!(q, 0.0, x, u, nothing)
    @test q == [Pair2(16, 20)]
    @test alloc_path(g!, q, 0.0, x, u, nothing) == 0
    constraint(ocp, :two).f(r, 0.0, x, u, nothing)
    @test r == [Pair2(6, 8), Pair2(8, 10)]
    constraint(ocp, :ends).f(q, x, x, nothing)
    @test q == [Pair2(2, 4)]
    @test mayer(ocp)(x, x, nothing) == Pair2(3, 4)
    # one value where two are expected
    one_value(p) = p
    bad = @def begin
        t ∈ [0, 1], time
        x ∈ R², state
        ẋ(t) == one_value(x₁(t))
        x₁(1) → min
    end
    e = thrown(() -> dynamics(bad)(r, 0.0, x, nothing, nothing))
    @test e isa DimensionMismatch
    @test occursin("has 1 values, 2 are expected", sprint(showerror, e))
end

@testset "collections that are not arrays" begin
    count_from(n) = Countdown(n)
    problem(n) = @def begin
        t ∈ [0, 1], time
        x ∈ R², state
        ẋ(t) == count_from(n)
        x₁(1) → min
    end
    @test dyn(problem(2), 0.0, x̂, nothing, nothing) == [2, 1]
    e = thrown(() -> dyn(problem(3), 0.0, x̂, nothing, nothing))
    @test e isa DimensionMismatch
    @test occursin("has 3 values, 2 are expected", sprint(showerror, e))
end

@testset "the functions made by @def: plain data, inferred, no allocation" begin
    ocp = @def begin
        t ∈ [0, 1], time
        x ∈ R², state
        u ∈ R, control
        ẋ(t) == [x₂(t), u(t)]
        x(0) == [1, 2]
        x₁(1)^2 + x₂(1) ≤ 4, ends
        x₁(t) + u(t) ≤ 9, mixed
        x₁(1) + ∫(u(t)^2) → min
    end
    c!, b! = path_constraints_nl(ocp).f!, boundary_constraints_nl(ocp).f!
    f!, f0, g = dynamics(ocp), lagrange(ocp), mayer(ocp)
    # the text of the statement is in the type: a field would prevent their use on a GPU
    for f in (f!, c!, b!, f0, g)
        @test isbits(f)
    end
    @test occursin("ẋ(t) == [x₂(t), u(t)]", sprint(show, f!))
    # the message of an error is not built when it is thrown, for the same reason
    e = try
        f!(zeros(3), 0.0, x̂, 5.0, nothing)
    catch err
        err
    end
    @test e isa DimensionMismatch && e.msg isa LazyString
    @test e.msg == "`ẋ(t) == [x₂(t), u(t)]`: the expression has 2 values, 3 are expected"
    # inferred, without allocation
    r, r2 = zeros(1), zeros(2)
    @test (@inferred f!(r2, 0.0, x̂, 5.0, nothing)) === nothing && r2 == [2, 5]
    @test (@inferred f0(0.0, x̂, 5.0, nothing)) == 25 && (@inferred g(x̂, ŷ, nothing)) == 3
    @inferred c!(r, 0.0, x̂, 5.0, nothing)
    @test r == [6]
    for f in (f!, c!)
        out = f === f! ? r2 : r
        alloc_path(f, out, 0.0, x̂, 5.0, nothing)
        @test alloc_path(f, out, 0.0, x̂, 5.0, nothing) == 0
    end
    e = zeros(dimension(boundary_constraints_nl(ocp)))
    @inferred b!(e, x̂, ŷ, nothing)
    alloc_endpoint(b!, e, x̂, ŷ, nothing)
    @test alloc_endpoint(b!, e, x̂, ŷ, nothing) == 0
    alloc_value(f0, 0.0, x̂, 5.0, nothing), alloc_value(g, x̂, ŷ, nothing)
    @test alloc_value(f0, 0.0, x̂, 5.0, nothing) == 0 == alloc_value(g, x̂, ŷ, nothing)
end

@testset "wrong length at run time" begin
    z = zeros(3)
    ocp = @def begin
        t ∈ [0, 1], time
        x ∈ R², state
        ẋ(t) == z
        x₁(1) → min
    end
    e = @thrown dyn(ocp, 0.0, x̂, nothing, nothing)
    @test e isa DimensionMismatch && occursin("ẋ(t) == z", e.msg)
end

# The problems of TestKit, written as blocks: same getters, same values of the functions.
function abstract_problems()
    Cd, β, Tmax, b = 310.0, 500.0, 3.5, 2.0
    r0, v0, m0, mf, vmax = 1.0, 0.0, 1.0, 0.6, 0.1
    return (
        double_integrator_energy=@def(
            begin
                t ∈ [0, 1], time
                x = (q, v) ∈ R², state
                u ∈ R, control
                ẋ(t) == [v(t), u(t)]
                ∫(u(t)^2) / 2 → min
                [q(0), v(0), q(1), v(1)] == [-1, 0, 0, 0], endpoints
            end
        ),
        double_integrator_time=@def(
            begin
                tf ∈ R, variable
                t ∈ [0, tf], time
                x ∈ R², state
                u ∈ R, control
                ẋ(t) == [x₂(t), u(t)]
                tf → min
                [x(0); x(tf)] == [-1, 0, 0, 0]
                -1 ≤ u(t) ≤ 1
                tf ≥ 0.05
            end
        ),
        goddard=@def(
            begin
                tf ∈ R, variable
                t ∈ [0, tf], time
                x = (r, v, m) ∈ R³, state
                u ∈ R, control
                D = Cd * v(t)^2 * exp(-β * (r(t) - 1))
                ẋ(t) ==
                [v(t), -D / m(t) - 1 / r(t)^2 + Tmax * u(t) / m(t), -b * Tmax * u(t)]
                r(tf) → max
                [r(0), v(0), m(0), m(tf)] == [r0, v0, m0, mf], endpoints
                r(t) ≥ r0, r_min
                0 ≤ v(t) ≤ vmax, v_box
                mf ≤ m(t) ≤ m0, m_box
                0 ≤ u(t) ≤ 1, u_box
                tf ≥ 0.01, tf_min
            end
        ),
        free_times=@def(
            begin
                w = (t0, tf) ∈ R², variable
                s ∈ [t0, tf], time
                y ∈ R, state
                c ∈ R, control
                ẏ(s) == c(s)
                tf - t0 + ∫(y(s)^2) → min
                [y(t0), y(tf)] == [0, 1]
                0.1 ≤ tf ≤ 10
            end
        ),
        control_free=@def(
            begin
                a ∈ R, variable
                t ∈ [0, 1], time
                x ∈ R, state
                ẋ(t) == a * x(t)
                (x(1) - 2)^2 → min
                x(0) == 1
                -5 ≤ a ≤ 5
            end
        ),
        variable_only=@def(
            begin
                p ∈ R², variable
                t ∈ [0, 2], time
                x ∈ R², state
                ẋ(t) == [p₁ * x₂(t), -p₂ * x₁(t)]
                sum(abs2, x(2)) + sum(abs2, p) → min
                x(0) == [1, 0]
            end
        ),
        partial_dynamics=@def(
            begin
                t ∈ [0, 1], time
                x ∈ R³, state
                u ∈ R², control
                ∂(x₃)(t) == u₂(t)
                ∂(x[1:2])(t) == [x₂(t), u₁(t)]
                ∫(sum(abs2, u(t))) → min
                [x(0); x(1)] == [0, 0, 0, 1, 0, 1]
            end
        ),
        nonautonomous=@def(
            begin
                t ∈ [1, 3], time
                x ∈ R, state
                u ∈ R, control
                ẋ(t) == t * u(t)
                ∫(t * u(t)^2) → min
                -1 ≤ x(t) - t ≤ 1
            end
        ),
    )
end

@testset "TestKit problem $k" for (k, ocp) in pairs(abstract_problems())
    tp = TestKit.problem(k)
    ref = build(tp.pre)
    @test isempty(TestKit.check_getters(ocp, tp.expected))
    @test isempty(TestKit.check_conventions(ocp))
    @test is_autonomous(ocp) == is_autonomous(ref)
    @test constraint_labels(ocp) == constraint_labels(ref)
    path_args = TestKit.sample_arguments(OptimalControlModels.PathShape(), ref)
    end_args = TestKit.sample_arguments(OptimalControlModels.EndpointShape(), ref)
    @test dyn(ocp, path_args...) ≈ dyn(ref, path_args...)
    has_mayer_cost(ref) && @test mayer(ocp)(end_args...) ≈ mayer(ref)(end_args...)
    has_lagrange_cost(ref) &&
        @test lagrange(ocp)(path_args...) ≈ lagrange(ref)(path_args...)
    for l in constraint_labels(ref)
        args = kind(ref, l) in (:boundary, :variable) ? end_args : path_args
        @test con(ocp, l, args...) ≈ con(ref, l, args...)
        @test constraint_bounds(ocp, l) == constraint_bounds(ref, l)
    end
end

@testset "single statements and blocks" begin
    st(e) = Syntax.parse_block(e)
    @test length(st(:(a == 1))) == 1
    @test length(st(quote
        a == 1
        begin
            b == 1
            c == 1
        end
    end)) == 3
    @test Syntax.undotted(:ẋ) === :x && Syntax.undotted(:ẋ₁) === :x₁
    @test isnothing(Syntax.undotted(:x))
    @test Syntax.superscript_dimension(Symbol("R²¹")) == 21
    @test isnothing(Syntax.superscript_dimension(Symbol("Rⁿ")))
end

@testset "a cost is a number" begin
    # the expression shows its length: an error of the block
    for f in (
        () -> @def(
            begin
                t ∈ [0, 1], time
                x ∈ R², state
                u ∈ R, control
                ẋ(t) == [x₂(t), u(t)]
                x(1) → min
            end
        ),
        () -> @def(
            begin
                t ∈ [0, 1], time
                x ∈ R², state
                u ∈ R, control
                ẋ(t) == [x₂(t), u(t)]
                ∫(x(t)) → min
            end
        ),
        () -> @def(
            begin
                t ∈ [0, 1], time
                x ∈ R³, state
                u ∈ R, control
                ẋ(t) == [x₂(t), u(t), 0]
                x[1:2](1) → min
            end
        ),
        () -> @def(
            begin
                v ∈ R², variable
                t ∈ [0, 1], time
                x ∈ R, state
                u ∈ R, control
                ẋ(t) == u(t)
                v → min
            end
        ),
    )
        e = thrown(f)
        @test e isa ParsingError
        @test any(contains("is not a scalar: it has length 2"), reasons(e))
    end
    # otherwise, an error of the function, with the statement
    ocp = @def begin
        t ∈ [0, 1], time
        x ∈ R², state
        u ∈ R, control
        ẋ(t) == [x₂(t), u(t)]
        2x(1) + ∫(x(t) .* u(t)) → min
    end
    for e in (
        thrown(() -> mayer(ocp)([1.0, 2.0], [1.0, 2.0], nothing)),
        thrown(() -> lagrange(ocp)(0.0, [1.0, 2.0], 1.0, nothing)),
    )
        @test e isa DimensionMismatch
        @test contains(e.msg, "2 * x(1) + ∫(x(t) .* u(t)) → min")
        @test contains(e.msg, "a vector of length 2, not a number")
    end
    # an argument of dimension 1 is a number, and so are an entry and a product
    ocp = @def begin
        v ∈ R, variable
        t ∈ [0, 1], time
        x ∈ R², state
        u ∈ R, control
        ẋ(t) == [x₂(t), u(t)]
        x[1](1) + v + ∫(x(t)' * x(t) + u(t)) → min
    end
    x = [1.0, 2.0]
    g, l = mayer(ocp), lagrange(ocp)
    @test (@inferred g(x, x, 3.0)) === 4.0 && (@inferred l(0.0, x, 1.0, 3.0)) === 6.0
    alloc_cost(g, x, x, 3.0), alloc_cost(l, 0.0, x, 1.0, 3.0)
    @test alloc_cost(g, x, x, 3.0) == 0 && alloc_cost(l, 0.0, x, 1.0, 3.0) == 0
    @test mayer(@update(
        ocp,
        begin
            v → min, replace
        end
    ))(x, x, 3.0) === 3.0
    @test lagrange(@update(
        ocp,
        begin
            ∫(u(t)) → min, replace
        end
    ))(0.0, x, 1.0, 3.0) === 1.0
end

@testset "names that are values of Julia" begin
    for n in (:Inf, :NaN, :nothing, :missing, true, false)
        blocks = Any[
            quote
                $n ∈ R, variable
            end,
            quote
                $n ∈ R², state
            end,
            quote
                x = ($n, q) ∈ R², state
            end,
            quote
                t ∈ [0, 1], time
                x ∈ R, state
                x(0) == 1, $n
            end,
        ]
        what = ["an argument", "an argument", "a component", "a label"]
        for (b, w) in zip(blocks, what)
            e = thrown(() -> Core.eval(@__MODULE__, :(@def $b)))
            e isa LoadError && (e = e.error)
            @test e isa ParsingError
            @test any(r -> contains(r, "`$n` cannot be") && contains(r, w), reasons(e))
        end
    end
    # in a formula, and an integer label, they keep their meaning
    ocp = @def begin
        t ∈ [0, 1], time
        x ∈ R, state
        u ∈ R, control
        ẋ(t) == u(t)
        -Inf ≤ u(t) ≤ 1, (1)
        x(0) == 0, (0)
        ∫(u(t)^2) → min
    end
    @test constraint_labels(ocp) == [:eq1, :eq0]
end

end # module

@testset "a cost that reads nothing of the problem" begin
    tf, c = 2.0, [1.0]
    cost(e) = @eval let tf = $tf, c = $c
        @def begin
            t ∈ [0, tf], time
            x ∈ R, state
            u ∈ R, control
            x(0) == 1
            ẋ(t) == u(t)
            $e
        end
    end
    for (e, name, value) in (
        (:(tf → min), "`tf ∈ R, variable`", "write `\$tf`"),
        (:(tf + ∫(u(t)^2) → min), "`tf ∈ R, variable`", "write `\$tf`"),
        (:(2c[1] → max), "`tf ∈ R, variable`", "write `\$(2 * c[1])`"),
        (:(T → min), "`T ∈ R, variable`", "write `\$T`"),      # not defined either
    )
        err = try
            cost(e)
            nothing
        catch e
            e isa LoadError ? e.error : e
        end
        @test err isa ParsingError
        msg = sprint(showerror, err)
        @test contains(msg, "contains no name of the problem")
        @test contains(msg, name) && contains(msg, value)
    end
    for e in (:(0 → min), :(-1 / 2 → min), :(∫(1) → min), :(1 + ∫(u(t)^2) → min))
        @test cost(e) isa Model
    end
    ocp = @def begin
        t ∈ [0, 1], time
        x ∈ R, state
        u ∈ R, control
        x(0) == 1
        ẋ(t) == u(t)
        $tf → min
    end
    @test ocp isa Model
end

@testset "a relation is not a side of a constraint" begin
    wrong(e) =
        try
            @eval @def begin
                t ∈ [0, 1], time
                x ∈ R², state
                u ∈ R, control
                $e
                ẋ(t) == [x₂(t), u(t)]
                ∫(u(t)^2) → min
            end
            ""
        catch e
            sprint(showerror, e isa LoadError ? e.error : e)
        end
    for e in (:((0 ≤ x₁(t)) ≤ 1), :(0 ≤ (x₁(t) ≤ 1)))
        @test contains(wrong(e), "write `0 ≤ x₁(t) ≤ 1` without parentheses")
    end
    @test contains(wrong(:((1 ≥ x₁(t)) ≥ 0)), "write `1 ≥ x₁(t) ≥ 0` without parentheses")
    for e in (
        :((x₁(t) ≤ 1) ≥ 1),
        :((x₁(t) < 1) == 1),
        :((x₁(t) ≤ 1) == true),
        :(0 ≤ (x₁(t) == 1) ≤ 1),
        :((0 ≤ x₁(t) ≤ 1) ≤ 1),
    )
        @test contains(wrong(e), "is a relation, true or false")
    end
    # inside a call, and on the right of a dynamics, it is a formula
    ocp = @def begin
        t ∈ [0, 1], time
        x ∈ R, state
        u ∈ R, control
        ifelse(t ≤ 0.5, x(t), 2x(t)) ≤ 1
        (t ≤ 0.5 ? x(t) : 2x(t)) ≤ 3, two
        ẋ(t) == (t ≤ 0.5)
        ∫(u(t)^2) → min
    end
    @test ocp isa Model
    # a formula that binds less than `≤` is shown in parentheses
    @test contains(sprint(show, MIME"text/plain"(), ocp), " (t ≤ 0.5 ? x(t) : 2")
    D = OptimalControlModels.Display
    @test D.bounds_text([0], [1], "x₁(t) ≤ 1") == "0 ≤ (x₁(t) ≤ 1) ≤ 1"
    @test D.bounds_text([1], [1], "a || b") == "(a || b) = 1"
    @test D.bounds_text([0], [1], "x₁(t) + 2") == "0 ≤ x₁(t) + 2 ≤ 1"
    @test D.bounds_text([0], [1], "·") == "0 ≤ · ≤ 1"
end

# an error that a setter does not expect is reported with the statement
@testset "a value that a setter does not take" begin
    e = try
        @def begin
            x ∈ R^$(typemax(Int)), state
        end
        nothing
    catch err
        err
    end
    @test e isa ParsingError && startswith(only(e.issues).msg, "not accepted: ")
end
