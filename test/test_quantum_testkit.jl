module TestQuantumTestKit

using Test, LinearAlgebra
using OptimalControlModels
using OptimalControlModels.Quantum
using OptimalControlModels.TestKit: check_conventions, check_getters, check_problem
using OptimalControlModels.Quantum.QuantumTestKit: problem, problems
const OCM = OptimalControlModels

@testset "every problem passes every checker" begin
    @test problems() == [:two_spin_gate, :state_transfer, :spin_chain, :spin_flip]
    for p in problems()
        issues = check_problem(problem(p))
        @test isempty(issues)
        isempty(issues) || foreach(i -> @info(p, i.reason), issues)
        # the dynamics is that of the matrix of the Hamiltonian
        qu = build(problem(p).pre)
        q, m = initial_state(qu), control_dimension(qu)
        u = m == 1 ? 0.3 : fill(0.3, m)
        v = has_variable(qu) ? 2.0 : nothing
        dq = similar(q)
        dynamics(qu)(dq, 0.2, q, u, v)
        @test dq ≈ -im * hamiltonian_matrix(qu, 0.2, u, v) * q
    end
    @test_throws IncorrectArgument problem(:nope)
end

# the solution at `tf` for a constant control
function final_state(qu, tf, u, v=nothing)
    return exp(-im * tf * hamiltonian_matrix(qu, 0.0, u, v)) * initial_state(qu)
end

@testset "the problems make sense" begin
    # the gate can be reached: the matrices -iH generate su(4), of dimension 15
    qu = build(problem(:two_spin_gate).pre)
    H(u) = -im * hamiltonian_matrix(qu, 0.0, u, nothing)
    basis = [vec(H([0, 0])), vec(H([1, 0])), vec(H([0, 1]))]
    rk(b) = rank(reduce(hcat, b); atol=1e-8)
    k = 0
    while k < length(basis)
        k += 1
        for j in 1:k
            A, B = reshape(basis[k], 4, 4), reshape(basis[j], 4, 4)
            C = vec(A * B - B * A)
            norm(C) > 1e-8 || continue
            new = [basis; [C / norm(C)]]
            # real combinations
            real_rank(b) = rk([[real(x); imag(x)] for x in b])
            real_rank(new) > real_rank(basis) && (basis = new)
        end
    end
    @test length(basis) == 15
    # the transfer is exact for this control, and the duration is bounded
    qu = build(problem(:state_transfer).pre)
    tf = 5.0
    u = fill(π / (sqrt(2) * tf), 2)
    @test abs(mayer(qu)(initial_state(qu), final_state(qu, tf, u, tf), tf)) < 1e-12
    @test OCM.upper_bounds(variable_constraints_box(qu)) == [10]
    # rotations of all the spins commute with the couplings
    qu = build(problem(:spin_chain).pre)
    @test abs(mayer(qu)(initial_state(qu), final_state(qu, 1, fill(π, 4)), nothing)) < 1e-12
end

@testset "checkers detect problems" begin
    qu = build(problem(:two_spin_gate).pre)
    issues = check_getters(qu, (site_count=3, nope_getter=1, (quantum_state!)=1))
    @test length(issues) == 3
    @test occursin("site_count returned 2, expected 3", issues[1].reason)
    pre = PreModel(qu)
    hamiltonian_term!(pre, 1, [0 1; 1 0], (t, u, v) -> im * u[1]; uses=:control, label=:c)
    issues = check_conventions(build(pre))
    @test length(issues) == 1 && occursin(":c does not return a real", issues[1].reason)
    # the getters of a quantum model are not those of a model
    ocp = build(OptimalControlModels.TestKit.problem(:control_free).pre)
    @test length(check_getters(ocp, (site_count=1,))) == 1
end

end # module
