# The minimal domain submodule of test/domains/, written with the public API and the domain
# interface only (the guard of test_meta.jl checks it).
include(joinpath("domains", "MatrixDomain.jl"))
using .MatrixDomain

@testset "a domain written outside the package" begin
    ocp = matrix_problem(2)
    @test ocp isa MatrixModel
    @test state_dimension(ocp) == 4
    @test state_name(ocp) == "X"
    @test matrix_order(ocp) == 2
    @test is_autonomous(ocp) && has_control(ocp) && !has_variable(ocp)
    # the round trip of the package holds for the new model type
    @test build(PreModel(ocp)) == ocp
    @test hash(build(PreModel(ocp))) == hash(ocp)
    # the dynamics sees vec(X)
    dx = zeros(4)
    dynamics(ocp)(dx, 0.0, [1.0, 2.0, 3.0, 4.0], 2.0, nothing)
    @test dx == [2.0, 4.0, 6.0, 8.0]
    f = dynamics(ocp)
    @test (@inferred f(dx, 0.0, [1.0, 2.0, 3.0, 4.0], 2.0, nothing)) === nothing
    @test (@inferred dynamics(ocp)) === f
    # the functions of the problem, called by the test kit
    @test length(dynamics_parts(ocp)) == 1 && first(only(dynamics_parts(ocp))) == 1:4
    @test isempty(OptimalControlModels.TestKit.check_conventions(ocp))
    # its statement of @def, and the errors of its setter
    pre = PreModel()
    @update! pre begin
        Y ∈ Mat^3, state
    end
    @test pre.state == MatrixState("Y", 3)
    e = try
        matrix_state!(PreModel(), 0)
    catch e
        e
    end
    @test e isa IncorrectArgument && e.got == "0"
    @test_throws PreconditionError matrix_state!(pre, 2)          # declared already
    @test_throws ParsingError @update! PreModel() begin
        Y ∈ Mat(3), state
    end
    # its display
    text = sprint(show, MIME"text/plain"(), ocp)
    @test startswith(text, "Matrix optimal control problem")
    @test occursin("X ∈ R^(2×2), seen as vec(X)", text)
end
