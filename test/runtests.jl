using OptimalControlModels
using OptimalControlModels: Basics, Arguments, Times
using Test
using Aqua

const OCM = OptimalControlModels

@testset "OptimalControlModels" begin
    @testset "Basics" include("test_basics.jl")
    @testset "Arguments" include("test_arguments.jl")
    @testset "Times" include("test_times.jl")
    @testset "Aqua" begin
        Aqua.test_all(OptimalControlModels)
    end
end
