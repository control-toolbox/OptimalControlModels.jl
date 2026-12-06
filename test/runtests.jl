using OptimalControlModels
using Test
using Aqua

@testset "OptimalControlModels" begin
    @testset "Aqua" begin
        Aqua.test_all(OptimalControlModels)
    end
end
