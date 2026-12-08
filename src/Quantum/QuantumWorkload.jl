"""
Code run when the package is precompiled, as in `Workload`, for the blocks of quantum problems.
"""
module QuantumWorkload

using PrecompileTools: @compile_workload, @setup_workload
using ..Abstract: @def, @update
using ..Definitions: expression
using ..Operators: basis_state, spin_matrices
using ..Functionals: gate_infidelity, expectation
using ..QuantumModels: hamiltonian_coefficients

@setup_workload begin
    J = [1.0, 2.0]
    V = [1 0 0 0; 0 1 0 0; 0 0 0 1; 0 0 1 0]
    P = [1 0; 0 0]
    @compile_workload begin
        qu = @def begin
            t ∈ [0, 1], time
            U ∈ L(C² ⊗ C²), state
            u ∈ R², control
            (X, Y, Z) = spin_matrices, operators
            H = J[1] * Z₁ * Z₂ + u₁(t) * X₁ + ∑(u[a](t) * Y[a] for a in 1:2)
            U̇(t) == -im * H * U(t)
            u₁(t)^2 + u₂(t)^2 ≤ 1, disk
            gate_infidelity(U(1), V) + ∫(u₁(t)^2) → min
        end
        show(IOContext(devnull, :limit => true), MIME("text/plain"), qu)
        expression(qu)
        new = @update qu disk, remove
        new == qu
        hamiltonian_coefficients(qu)(zeros(4), 0.0, zeros(2), nothing)
        @def begin
            t ∈ [0, 1], time
            ψ ∈ C², state
            u ∈ R, control
            (X, Y, Z) = spin_matrices, operators
            ψ(0) == basis_state([2], [0])
            ψ̇(t) == -im * (Z₁ + u(t) * X₁) * ψ(t)
            -1 ≤ u(t) ≤ 1
            abs2(ψ₁(0.5)) ≤ 1, mid
            expectation(ψ(1), P) → min
        end
    end
end

end # module
