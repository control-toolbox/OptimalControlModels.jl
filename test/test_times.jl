using OptimalControlModels.Times:
    AbstractTimePoint,
    FixedTime,
    FreeTime,
    TimeRegistry,
    time_value,
    is_fixed,
    is_free,
    time_index,
    initial_point,
    final_point,
    interior_points

@testset "time points" begin
    t0 = FixedTime("t0", 0.0)
    tf = FreeTime("tf", 2)
    @test t0 isa AbstractTimePoint && tf isa AbstractTimePoint
    @test name(t0) == "t0" && name(tf) == "tf"
    @test is_fixed(t0) && !is_free(t0)
    @test is_free(tf) && !is_fixed(tf)
    @test time_index(tf) == 2
    @test_throws PreconditionError time_index(t0)
    @test time_value(t0, nothing) == 0.0
    @test time_value(t0, [1.0, 5.0]) == 0.0
    @test time_value(tf, [1.0, 5.0]) == 5.0
    @test_throws PreconditionError time_value(tf, nothing)
    @test time_value(FreeTime("tf", 1), 3.0) == 3.0
    @test_throws IncorrectArgument time_value(tf, 3.0)
    @test @inferred(time_value(tf, [1.0, 5.0])) == 5.0
    @test_throws IncorrectArgument time_value(FreeTime("tf", 3), [1.0, 2.0])
    @test FixedTime("t", 0) == FixedTime("t", 0.0)
    @test hash(FixedTime("t", 0)) == hash(FixedTime("t", 0.0))
    @test length(Set([FreeTime("tf", 1), FreeTime("tf", 1)])) == 1
    p = FixedTime("t", NaN)
    @test p == p
end

@testset "registry" begin
    r = TimeRegistry(FixedTime("t0", 0.0), FreeTime("tf", 1))
    @test initial_point(r) == FixedTime("t0", 0.0)
    @test final_point(r) == FreeTime("tf", 1)
    @test isempty(interior_points(r))
    @test r == TimeRegistry(FixedTime("t0", 0.0), FreeTime("tf", 1))
    @test r != TimeRegistry(FixedTime("t0", 1.0), FreeTime("tf", 1))
    @test @inferred(initial_point(r)) isa FixedTime{Float64}
end
