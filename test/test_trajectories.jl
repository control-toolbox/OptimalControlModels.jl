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
    @test X isa AbstractTrajectory{2}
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
    @test FunctionTrajectory(sin, ()) isa OCM.AbstractTrajectory{1}
    @test FunctionTrajectory(t -> [t, t], (2,)) isa OCM.AbstractTrajectory{2}
    @test_throws IncorrectArgument SampledTrajectory(g, [1.0 2.0 3.0])
    @test SampledTrajectory(g, [1.0 2.0 3.0]; size=(1,))(0.5) == [1.5]
end
