using OptimalControlModels.Trajectories:
    AbstractTrajectory,
    FunctionTrajectory,
    ConstantTrajectory,
    SampledTrajectory,
    AbstractInterpolation,
    Linear,
    PiecewiseConstant,
    interpolation,
    domain,
    with_domain

@testset "a function trajectory gives the values of its function" begin
    X = FunctionTrajectory(t -> [t, 2t], 2)
    @test X isa AbstractTrajectory{(2,)}
    @test dimension(X) == 2
    @test X(1.0) == [1.0, 2.0]
    @test X([0.0, 1.0, 2.0]) == [0.0 1.0 2.0; 0.0 2.0 4.0]
    @test time_grid(X) === nothing && interpolation(X) === nothing
    x = FunctionTrajectory(sin, 1)
    @test @inferred(x(0.5)) == sin(0.5)
    @test x([0.0, 0.5]) == sin.([0.0, 0.5])
    @test_throws IncorrectArgument FunctionTrajectory(sin, 0)
end

@testset "a constant trajectory has one value, a number in dimension 1" begin
    c = ConstantTrajectory(3.0)
    @test dimension(c) == 1 && c(10.0) == 3.0 && c([1.0, 2.0]) == [3.0, 3.0]
    C = ConstantTrajectory([1.0, 2.0])
    @test dimension(C) == 2 && C(0.0) == [1.0, 2.0]
    v = C(0.0)
    v[1] = 5.0
    @test C(0.0) == [1.0, 2.0]   # the stored value is not shared
    @test C([0.0, 1.0]) == [1.0 1.0; 2.0 2.0]
    @test_throws IncorrectArgument ConstantTrajectory([1.0])
    @test_throws IncorrectArgument ConstantTrajectory("a")
end

@testset "a sampled trajectory interpolates linearly by default" begin
    g = [0.0, 1.0, 3.0]
    x = SampledTrajectory(g, [0.0, 2.0, 6.0])
    @test interpolation(x) === Linear() && time_grid(x) == g && values(x) == [0, 2, 6]
    @test domain(x) == (0.0, 3.0)
    @test x(0.5) == 1.0 && x(2.0) == 4.0 && x(3.0) == 6.0 && x(0.0) == 0.0
    @test @inferred(x(0.25)) == 0.5
    X = SampledTrajectory(g, [0.0 2.0 6.0; 1.0 1.0 1.0])
    @test dimension(X) == 2
    @test X(0.5) == [1.0, 1.0]
    @test X([0.5, 2.0]) == [1.0 4.0; 1.0 1.0]
end

@testset "integer values are stored as floats and interpolated" begin
    X = SampledTrajectory([0.0, 1.0], [0 1; 2 4])
    @test X(0.5) == [0.5, 3.0]
    @test X([0.0, 0.5]) == [0.0 0.5; 2.0 3.0]
    x = SampledTrajectory([0.0, 1.0], [0, 1])
    @test x(0.5) == 0.5 && values(x) isa Vector{Float64}
end

@testset "a piecewise-constant trajectory is continuous from the right" begin
    g = [0.0, 1.0, 2.0]
    u = SampledTrajectory(g, [1.0, 2.0, 3.0]; interpolation=PiecewiseConstant())
    @test u(0.0) == 1.0 && u(0.999) == 1.0 && u(1.0) == 2.0 && u(2.0) == 3.0
    U = SampledTrajectory(g, [1.0 2.0 3.0; 0.0 0.0 0.0]; interpolation=PiecewiseConstant())
    @test U(1.5) == [2.0, 0.0]
end

@testset "a sampled grid is checked, never sorted" begin
    @test_throws IncorrectArgument SampledTrajectory([0.0, 2.0, 1.0], [1.0, 2.0, 3.0])
    @test_throws IncorrectArgument SampledTrajectory([0.0, 1.0, 1.0], [1.0, 2.0, 3.0])
    @test_throws IncorrectArgument SampledTrajectory(Float64[], Float64[])
    @test_throws IncorrectArgument SampledTrajectory([0.0, 1.0], [1.0, 2.0, 3.0])
    @test_throws IncorrectArgument SampledTrajectory([0.0, 1.0], ones(2, 3))
    @test_throws IncorrectArgument SampledTrajectory([0.0, 1.0], ones(1, 2))
    @test_throws IncorrectArgument SampledTrajectory(
        [0.0, 1.0], [1.0, 2.0]; domain=(0.5, 2.0)
    )
end

@testset "a grid inside its domain need not reach its ends: end values hold" begin
    x = SampledTrajectory([1.0, 2.0], [10.0, 20.0]; domain=(0.0, 3.0))
    @test x(0.0) == 10.0 && x(0.5) == 10.0 && x(2.5) == 20.0 && x(3.0) == 20.0
    X = SampledTrajectory([1.0, 2.0], [1.0 2.0; 3.0 4.0]; domain=(0.0, 3.0))
    @test X(0.0) == [1.0, 3.0] && X(3.0) == [2.0, 4.0]
end

@testset "a time outside the domain throws, up to rounding at its ends" begin
    x = SampledTrajectory([0.0, 1.0], [0.0, 1.0])
    @test_throws DomainError x(-0.1)
    @test_throws DomainError x(1.1)
    @test_throws DomainError x([0.5, 2.0])
    @test x(1.0 + eps()) == 1.0
    @test x(-eps()) == 0.0
    tf = 0.1 + 0.2   # 0.30000000000000004
    y = SampledTrajectory([0.0, tf], [0.0, 1.0])
    @test y(0.3) ≈ 1.0
    f = FunctionTrajectory(identity, 1; domain=(0.0, 1.0))
    @test_throws DomainError f(2.0)
    @test f(1.0) == 1.0
    @test_throws IncorrectArgument FunctionTrajectory(identity, 1; domain=(1.0, 0.0))
end

@testset "with_domain changes the domain of every trajectory" begin
    f = with_domain(FunctionTrajectory(identity, 1), (0.0, 1.0))
    @test domain(f) == (0.0, 1.0)
    @test_throws DomainError f(2.0)
    c = with_domain(ConstantTrajectory([1.0, 2.0]), (0.0, 1.0))
    @test_throws DomainError c(2.0)
    x = with_domain(SampledTrajectory([0.0, 1.0], [0.0, 1.0]), (-1.0, 2.0))
    @test x(2.0) == 1.0
    @test_throws IncorrectArgument with_domain(
        SampledTrajectory([0.0, 1.0], [0.0, 1.0]), (0.5, 2.0)
    )
end

@testset "in-place evaluation writes the batched values and checks sizes" begin
    X = SampledTrajectory([0.0, 1.0], [0.0 1.0; 2.0 4.0])
    out = zeros(2, 3)
    @test X(out, [0.0, 0.5, 1.0]) === out
    @test out == [0.0 0.5 1.0; 2.0 3.0 4.0]
    @test_throws IncorrectArgument X(zeros(3, 3), [0.0, 0.5, 1.0])
    o = zeros(2)
    @test X(o, 0.5) == [0.5, 3.0]
    x = SampledTrajectory([0.0, 1.0], [0.0, 1.0])
    o1 = zeros(2)
    @test x(o1, [0.0, 1.0]) == [0.0, 1.0]
    @test_throws IncorrectArgument x(zeros(1), 0.5)
    @test_throws DomainError X(o, 2.0)
end

@testset "evaluation of a sampled trajectory does not allocate" begin
    x = SampledTrajectory([0.0, 1.0, 2.0], [0.0, 1.0, 4.0])
    X = SampledTrajectory([0.0, 1.0, 2.0], [0.0 1.0 4.0; 1.0 1.0 1.0])
    U = SampledTrajectory(
        [0.0, 1.0, 2.0], [0.0 1.0 4.0; 1.0 1.0 1.0]; interpolation=PiecewiseConstant()
    )
    o = zeros(2)
    out = zeros(2, 3)
    ts = [0.0, 0.5, 1.5]
    @test allocs(x, 0.5) == 0
    @test allocs(X, o, 0.5) == 0
    @test allocs(U, o, 0.5) == 0
    @test allocs(X, out, ts) == 0
    @test allocs(x, zeros(3), ts) == 0
end

@testset "values that are arrays" begin
    M(t) = [t 2t; 3t 4t; 5t 6t]
    g = [0.0, 1.0, 2.0]
    V = cat(M.(g)...; dims=3)
    S = SampledTrajectory(g, V)
    @test S isa OCM.AbstractTrajectory{(3, 2)}
    @test OCM.dimension(S) == 6 && Basics.value_size(S) == (3, 2)
    @test values(S) == V && S(0.5) == M(0.5)
    @test S([0.5, 1.5]) == cat(M(0.5), M(1.5); dims=3)
    @test size(S(Float64[])) == (3, 2, 0)
    P = SampledTrajectory(g, V; interpolation=PiecewiseConstant())
    @test P(0.5) == M(0.0) && P(1.0) == M(1.0) && P(2.0) == M(2.0)
    F = FunctionTrajectory(M, (3, 2))
    C = ConstantTrajectory(M(1.0))
    @test F([0.0, 2.0]) == S([0.0, 2.0]) && C(7.0) == M(1.0)
    for X in (S, P, F, C)
        Y = OCM.with_domain(X, (-1.0, 3.0))
        @test Y isa OCM.AbstractTrajectory{(3, 2)} && OCM.domain(Y) == (-1.0, 3.0)
        out = zeros(3, 2)
        @test X(out, 0.5) === out && out == X(0.5)
        outs = zeros(3, 2, 2)
        @test X(outs, [0.5, 1.5]) == X([0.5, 1.5])
        @test_throws IncorrectArgument X(zeros(2, 3), 0.5)
        @test_throws IncorrectArgument X(zeros(3, 2, 3), [0.5, 1.5])
    end
    @test (@inferred S(0.5)) isa Matrix{Float64}
    @test (@inferred S([0.5, 1.5])) isa Array{Float64,3}
    @test allocs(S, zeros(3, 2), 0.5) == 0
    @test allocs(S, zeros(3, 2, 2), [0.5, 1.5]) == 0
    @test_throws IncorrectArgument SampledTrajectory([0.0, 1.0], V)
    @test_throws IncorrectArgument SampledTrajectory(g, V; size=(2, 3))
    @test_throws IncorrectArgument SampledTrajectory([0.0], fill(1.0))
    @test_throws IncorrectArgument OCM.SelectedTrajectory(S, [1])
    # sizes written as tuples for numbers and vectors
    @test FunctionTrajectory(sin, ()) isa OCM.AbstractTrajectory{()}
    @test FunctionTrajectory(t -> [t, t], (2,)) isa OCM.AbstractTrajectory{(2,)}
    @test_throws IncorrectArgument SampledTrajectory(g, [1.0 2.0 3.0])
    @test SampledTrajectory(g, [1.0 2.0 3.0]; size=(1,))(0.5) == [1.5]
end

@testset "the parameter is the size of the values, always a tuple" begin
    @test ConstantTrajectory(1.0) isa AbstractTrajectory{()}
    @test SampledTrajectory([0.0, 1.0], [1 2; 3 4]) isa AbstractTrajectory{(2,)}
    S = OCM.SelectedTrajectory
    X = FunctionTrajectory(t -> [t, 2t, 3t], 3)
    @test S(X, [2]) isa AbstractTrajectory{()} && S(X, [1, 2]) isa AbstractTrajectory{(2,)}
    # a vector of length 1 is a vector, and its component a number
    one_row = FunctionTrajectory(t -> [t], (1,))
    @test one_row isa AbstractTrajectory{(1,)} && one_row([0.0, 1.0]) == [0.0 1.0]
    @test S(one_row, [1])(0.5) === 0.5
end

@testset "batched values are inferred for every element type" begin
    g = [0.0, 1.0, 2.0]
    for T in (Float64, ComplexF64, BigFloat)
        X = SampledTrajectory(g, T[1 2 3; 4 5 6])
        @test (@inferred X([0.5, 1.5])) == [1.5 2.5; 4.5 5.5]
        @test eltype(@inferred X(Float64[])) === T && size(X(Float64[])) == (2, 0)
        x = SampledTrajectory(g, T[1, 2, 3])
        @test (@inferred x([0.5])) == [1.5] && eltype(x(Float64[])) === T
    end
    X = SampledTrajectory(Float32[0, 1], Float32[0 1; 1 2])
    @test (@inferred X(Float32[0.5])) isa Matrix{Float32} && X(0.5f0) isa Vector{Float32}
    @test X(Real[0, 0.5]) == [0.0 0.5; 1.0 1.5]
    F = FunctionTrajectory(t -> [t, 2t], 2)
    @test (@inferred F([0.5, 1.0])) == [0.5 1.0; 1.0 2.0]
    @test (@inferred F(Float64[])) isa Matrix{Float64}
end

@testset "batched values of a function take the common type of its values" begin
    F = FunctionTrajectory(t -> t ≤ 1 ? [0, 0] : [t - 1.0, 1.0], 2)
    @test F([0.0, 1.5]) == [0.0 0.5; 0.0 1.0] && F([0.0, 1.5]) isa Matrix{Float64}
    Z = FunctionTrajectory(t -> t == 0 ? [1.0, 0.0] : [cos(t) + 0im, -im * sin(t)], 2)
    @test Z([0.0, 0.5]) isa Matrix{ComplexF64} && Z([0.0, 0.5])[2, 2] == -im * sin(0.5)
    x = FunctionTrajectory(t -> t < 1 ? 1 : -0.5, 1)
    @test x([0.0, 2.0]) == [1.0, -0.5] && x([0.0, 2.0]) isa Vector{Float64}
    @test x(Float64[]) isa Vector{Float64}
end

# an interpolation, and trajectory types, of a producer
struct OtherInterpolation <: AbstractInterpolation end
struct OldParameter <: AbstractTrajectory{2} end
struct NoMethods <: AbstractTrajectory{(2,)} end

@testset "the family of interpolations is closed" begin
    e = try
        SampledTrajectory([0.0, 1.0], [0.0, 1.0]; interpolation=OtherInterpolation())
    catch e
        e
    end
    @test e isa IncorrectArgument && occursin("trajectory type", e.suggestion)
end

@testset "a trajectory without grid has no values" begin
    for X in (
        FunctionTrajectory(sin, 1),
        ConstantTrajectory([1.0, 2.0]),
        OCM.SelectedTrajectory(FunctionTrajectory(t -> [t, t], 2), [1]),
        NoMethods(),
    )
        @test values(X) === nothing && time_grid(X) === nothing
    end
end

@testset "components of a sampled trajectory: grid, values, allocations" begin
    S = OCM.SelectedTrajectory
    g = [0.0, 1.0, 2.0]
    V = [1.0 2.0 4.0; 0.0 -1.0 3.0; 5.0 5.0 6.0]
    ts = [0.0, 0.3, 1.0, 1.7, 2.0]
    for I in (Linear(), PiecewiseConstant()), T in (Float64, ComplexF64)
        X = SampledTrajectory(g, T.(V); interpolation=I)
        two, one = S(X, [3, 1]), S(X, [2])
        @test time_grid(two) === time_grid(X) && time_grid(one) === time_grid(X)
        @test interpolation(two) === I && interpolation(one) === I
        @test values(two) === nothing
        for t in ts
            @test two(t) == X(t)[[3, 1]] && one(t) === X(t)[2]
        end
        @test (@inferred two(ts)) == X(ts)[[3, 1], :] && (@inferred one(ts)) == X(ts)[2, :]
        # in place, and one component, without allocation
        out, outs, out1 = zeros(T, 2), zeros(T, 2, 5), zeros(T, 5)
        @test allocs(two, out, 0.3) == 0 && out == two(0.3)
        @test allocs(two, outs, ts) == 0 && outs == two(ts)
        @test allocs(one, out1, ts) == 0 && out1 == one(ts)
        @test allocs(OCM.value_at!, out, two, 1.7) == 0 && out == two(1.7)
        # two allocations at most for a new vector
        @test allocs(two, 0.3) ≤ allocs(X, 0.3)
    end
    # the types are those of the parent
    X = SampledTrajectory(
        Float32[0, 1], Float32[0 1; 1 2]; interpolation=PiecewiseConstant()
    )
    @test S(X, [2])(0.5) === X(0.5)[2] && S(X, [2])(0.5f0) === 1.0f0
    C = ConstantTrajectory([1.0, 2.0, 3.0])
    two, out = S(C, [3, 1]), zeros(2)
    @test allocs(two, out, 0.3) == 0 && out == [3.0, 1.0] && S(C, [2])(0.0) === 2.0
    F = S(FunctionTrajectory(t -> [t, 2t, 3t], 3), [3, 1])
    @test F(out, 2.0) == [6.0, 2.0]
end

@testset "a trajectory type with a missing method, or another parameter" begin
    X = NoMethods()
    @test_throws NotImplemented domain(X)
    @test_throws NotImplemented with_domain(X, (0.0, 1.0))
    @test_throws NotImplemented OCM.value_at(X, 0.0)
    e = try
        Basics.value_size(OldParameter())
    catch e
        e
    end
    @test e isa IncorrectArgument && occursin("AbstractTrajectory{(2,)}", e.suggestion)
end

# a number that is not a floating-point number, as a dual number: v + d ε, ε² = 0
struct Dual <: Real
    v::Float64
    d::Float64
end
Dual(x::Real) = Dual(Float64(x), 0.0)
Dual(x::Dual) = x
Base.convert(::Type{Dual}, x::Dual) = x
Base.convert(::Type{Dual}, x::Real) = Dual(x)
Base.promote_rule(::Type{Dual}, ::Type{<:Union{AbstractFloat,Integer}}) = Dual
Base.float(x::Dual) = x
for op in (:+, :-)
    @eval Base.$op(a::Dual, b::Dual) = Dual($op(a.v, b.v), $op(a.d, b.d))
end
Base.:-(a::Dual) = Dual(-a.v, -a.d)
Base.:*(a::Dual, b::Dual) = Dual(a.v * b.v, a.v * b.d + a.d * b.v)
Base.:/(a::Dual, b::Dual) = Dual(a.v / b.v, (a.d * b.v - a.v * b.d) / b.v^2)
Base.:<(a::Dual, b::Dual) = a.v < b.v
Base.:≤(a::Dual, b::Dual) = a.v ≤ b.v
Base.:(==)(a::Dual, b::Dual) = a.v == b.v
Base.isnan(a::Dual) = isnan(a.v)
Base.isfinite(a::Dual) = isfinite(a.v)
Base.abs(a::Dual) = a.v < 0 ? -a : a
Base.eps(a::Dual) = eps(a.v)
Base.zero(::Type{Dual}) = Dual(0.0, 0.0)
Base.one(::Type{Dual}) = Dual(1.0, 0.0)
Base.zero(::Dual) = zero(Dual)
Base.one(::Dual) = one(Dual)

@testset "the times of a sampled trajectory may be dual numbers" begin
    X = SampledTrajectory([0.0, 2.0], [0.0 4.0; 1.0 1.0])
    Y = with_domain(X, (Dual(0.0), Dual(2.0, 1.0)))
    @test domain(Y)[2].d == 1.0
    @test [z.v for z in Y(1.0)] == [2.0, 1.0]
    @test [z.d for z in Y(Dual(1.0, 1.0))] == [2.0, 0.0]
    @test [z.v for z in Y([0.5, 1.0])] == [1.0 2.0; 1.0 1.0]
    # a floating-point grid keeps its type
    Z = with_domain(SampledTrajectory(Float32[0, 1], Float32[0, 1]), (0.0, 1.0))
    @test domain(Z) === (0.0f0, 1.0f0)
end

@testset "the size of the values in the type" begin
    g, M = [0.0, 1.0, 2.0], [1.0 2.0 3.0; 4.0 5.0 6.0]
    X = @inferred SampledTrajectory{(2,)}(g, M)
    @test typeof(X) === typeof(SampledTrajectory(g, M)) && X(0.5) == [1.5, 4.5]
    z = @inferred SampledTrajectory{()}(g, M[1, :]; domain=(0.0, 3.0))
    @test z(0.5) == 1.5 && OCM.domain(z) == (0.0, 3.0)
    @test (@inferred SampledTrajectory{(1,)}(g, M[1:1, :]))(0.0) == [1.0]
    c = @inferred ConstantTrajectory{(2,)}([1, 2]; domain=(0, 1))
    @test c(0.5) == [1, 2] &&
        typeof(c) === typeof(ConstantTrajectory([1, 2]; domain=(0, 1)))
    @test (@inferred ConstantTrajectory{()}(3.0))(0) === 3.0
    S = @inferred OCM.SelectedTrajectory{(2,)}(X, [2, 1])
    @test S(0.0) == [4.0, 1.0]
    @test (@inferred OCM.SelectedTrajectory{()}(X, [2]))(0.0) === 4.0
    @test typeof(@inferred OCM.Trajectories.with_domain(S, (0.0, 2.0))) === typeof(S)
    for f in (
        () -> SampledTrajectory{(3,)}(g, M),
        () -> SampledTrajectory{()}(g, M),
        () -> SampledTrajectory{2}(g, M),
        () -> ConstantTrajectory{(3,)}([1, 2]),
        () -> ConstantTrajectory{()}([1, 2]),
        () -> ConstantTrajectory{(0,)}(Float64[]),
        () -> OCM.SelectedTrajectory{(1,)}(X, [1]),
        () -> OCM.SelectedTrajectory{(2,)}(X, [1]),
    )
        @test_throws IncorrectArgument f()
    end
    e = try
        ConstantTrajectory{()}([1, 2])
    catch err
        err
    end
    @test (e.got, e.expected) == ("(2,)", "()")
    e = try
        ConstantTrajectory{(2, 3)}(zeros(3, 2))
    catch err
        err
    end
    @test (e.got, e.expected) == ("(3, 2)", "(2, 3)")
end
