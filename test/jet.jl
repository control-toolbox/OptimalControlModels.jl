# Static analysis with JET, run by CI on the current Julia release (not part of runtests.jl,
# since JET versions are tied to Julia minor versions):
#   julia -e 'using Pkg; Pkg.activate(temp=true); Pkg.develop(path=pwd()); Pkg.add("JET"); include("test/jet.jl")'
using JET: JET, @test_opt
using Test: @testset, @test
using Logging: with_logger, NullLogger
using OptimalControlModels
using OptimalControlModels.Quantum
using OptimalControlModels: TestKit

JET.test_package(OptimalControlModels; target_modules=(OptimalControlModels,))

# The functions of a model, called as a solver would, are free of runtime dispatch: the
# dynamics, the path constraints and the costs of the test problems.
arg(d) =
    if d == 0
        nothing
    elseif d == 1
        0.5
    else
        fill(0.5, d)
    end
@testset "callbacks of $p" for p in TestKit.problems()
    ocp = with_logger(() -> build(TestKit.problem(p).pre), NullLogger())
    n, m, q = state_dimension(ocp), control_dimension(ocp), variable_dimension(ocp)
    x, u, v = arg(n), arg(m), arg(q)
    f = dynamics(ocp)
    @test_opt target_modules = (OptimalControlModels,) f(zeros(n), 0.0, x, u, v)
    pb = path_constraints_nl(ocp)
    g = pb.f!
    @test_opt target_modules = (OptimalControlModels,) g(zeros(dimension(pb)), 0.0, x, u, v)
    if has_lagrange_cost(ocp)
        f0 = lagrange(ocp)
        @test_opt target_modules = (OptimalControlModels,) f0(0.0, x, u, v)
    end
    if has_mayer_cost(ocp)
        g0 = mayer(ocp)
        @test_opt target_modules = (OptimalControlModels,) g0(x, x, v)
    end
end

# The same for the functions made by `@def`.
@testset "callbacks of a block" begin
    z = [1.0, 2.0]
    ocp = @def begin
        v ∈ R, variable
        t ∈ [0, 1], time
        x ∈ R², state
        u ∈ R, control
        ẋ(t) == [x₂(t), v * u(t)]
        x₁(t)^2 + u(t) ≤ 4
        x(t) .* z ≤ [5, 5]
        x₁(0)^2 + x₂(1) == 1
        x₁(1)^2 + ∫(t * u(t)^2) → min
    end
    x = [0.1, 0.2]
    c, b = path_constraints_nl(ocp), boundary_constraints_nl(ocp)
    f!, c!, b!, f0, g = dynamics(ocp), c.f!, b.f!, lagrange(ocp), mayer(ocp)
    @test_opt target_modules = (OptimalControlModels,) f!(zeros(2), 0.0, x, 0.5, 0.5)
    @test_opt target_modules = (OptimalControlModels,) c!(zeros(3), 0.0, x, 0.5, 0.5)
    @test_opt target_modules = (OptimalControlModels,) b!(zeros(1), x, x, 0.5)
    @test_opt target_modules = (OptimalControlModels,) f0(0.0, x, 0.5, 0.5)
    @test_opt target_modules = (OptimalControlModels,) g(x, x, 0.5)
end

@testset "callbacks of a quantum block" begin
    qu = @def begin
        t ∈ [0, 1], time
        ψ ∈ C², state
        u ∈ R, control
        (X, Y, Z) = spin_matrices, operators
        H = Z₁ + u(t) * X₁
        ψ(0) == [1, 0]
        ψ̇(t) == -im * H * ψ(t)
        u(t)^2 ≤ 4
        abs2(ψ₂(1)) + ∫(abs2(ψ₁(t)) + u(t)^2) → min
    end
    q = ComplexF64[0.6, 0.8im]
    c! = constraint_block(qu, :input).f!
    f0, g = lagrange(qu), mayer(qu)
    @test_opt target_modules = (OptimalControlModels,) c!(zeros(1), 0.0, 0.5, nothing)
    @test_opt target_modules = (OptimalControlModels,) f0(0.0, q, 0.5, nothing)
    @test_opt target_modules = (OptimalControlModels,) g(q, q, nothing)
end

# What a consumer reads, changes and builds has a type known to the compiler (the same program
# as that of the workflow "Trim"; here the check names the dynamic call).
module Consumer
include(joinpath(@__DIR__, "trim", "consumer.jl"))
end
@testset "what a consumer reads" begin
    for f in (
        Consumer.read_model,
        Consumer.call_functions,
        Consumer.change_numbers,
        Consumer.read_solution,
        Consumer.meet_errors,
        Consumer.read_quantum,
    )
        @test_opt target_modules = (OptimalControlModels, Consumer) f()
        f()
    end
    @test Consumer.FAILED[] == 0
end
