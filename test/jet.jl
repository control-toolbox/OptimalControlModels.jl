# Static analysis with JET, run by CI on the current Julia release (not part of runtests.jl,
# since JET versions are tied to Julia minor versions):
#   julia -e 'using Pkg; Pkg.activate(temp=true); Pkg.develop(path=pwd()); Pkg.add("JET"); include("test/jet.jl")'
using JET: JET, @test_opt
using Test: @testset, @test
using Logging: with_logger, NullLogger
using OptimalControlModels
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
