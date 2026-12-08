"""
Test problems for the packages that consume quantum models, as those of `TestKit`, whose checkers
(`check_problem`, `check_getters`, `check_round_trip`, `check_conventions`) accept them.
"""
module QuantumTestKit

using Compat: @compat
using DocStringExtensions
using LinearAlgebra: I
using ..Basics
using ..Functionals
using ..QuantumConstraints
using ..QuantumModels
using ..Models
using ..Operators
using ..PreModels
using ..Constraints: constraint!
using ..QuantumSetters
using ..TestKit: TestKit, TestProblem, _samples, _try
import ..TestKit:
    _term_name,
    block_callbacks,
    check_dynamics!,
    getter_modules,
    sample_arguments,
    state_sample,
    term_callback

# not exported: `TestKit` exports the same names
@compat public problems, problem

# ---------------------------------------------------------------------------------------
# Problems
# ---------------------------------------------------------------------------------------

# a gate on two coupled spins, one of them being driven; the coupling with X₂ is what moves the
# other one
function two_spin_gate()
    X, Y, Z = spin_matrices(2)
    CNOT = [1 0 0 0; 0 1 0 0; 0 0 0 1; 0 0 1 0]
    pre = PreModel()
    time!(pre; t0=0, tf=4)
    quantum_state!(pre, [2, 2], :propagator, "U")
    control!(pre, 2)
    hamiltonian_term!(pre, 2, Z, 0.3; label=:shift)
    hamiltonian_term!(pre, (1, 2), kron(Z, Z), 1.2; label=:coupling_z)
    hamiltonian_term!(pre, (1, 2), kron(Z, X), 0.4; label=:coupling_x)
    hamiltonian_term!(pre, 1, X, (t, u, v) -> u[1]; uses=:control, label=:drive_x)
    hamiltonian_term!(pre, 1, Y, (t, u, v) -> u[2]; uses=:control, label=:drive_y)
    disk(r, t, u, v) = (r[1]=u[1]^2 + u[2]^2; nothing)
    constraint!(pre, :input; f=disk, ub=1, label=:disk)
    objective!(pre, :min; mayer=GateInfidelity(CNOT))
    time_dependence!(pre; autonomous=true)
    return TestProblem(
        :two_spin_gate,
        pre,
        (
            state_dimension=4,
            control_dimension=2,
            variable_dimension=0,
            site_dimensions=[2, 2],
            site_count=2,
            state_count=4,
            state_shape=:propagator,
            initial_state=Matrix{ComplexF64}(I, 4, 4),
            locality=2,
            final_time=4.0,
            has_mayer_cost=true,
            has_lagrange_cost=false,
            has_input_cost=false,
            is_autonomous=true,
            constraint_kinds=(:input,),
            constraint_labels=[:disk],
        ),
    )
end

# a transition of a three-level system in free time, with a bound on the population of the
# intermediate level at one instant
function state_transfer()
    e = basis_states([3], [[0], [1], [2]])
    pre = PreModel()
    variable!(pre, 1, "tf")
    time!(pre; t0=0, indf=1)
    time_point!(pre, "half"; t=0.5)
    quantum_state!(pre, [3], :state, "ψ")
    control!(pre, 2)
    initial_state!(pre, e[:, 1])
    coupling(i) = [(j, k) in ((i, i + 1), (i + 1, i)) for j in 1:3, k in 1:3]
    hamiltonian_term!(pre, 1, coupling(1), (t, u, v) -> u[1]; uses=:control)
    hamiltonian_term!(pre, 1, coupling(2), (t, u, v) -> u[2]; uses=:control)
    constraint!(pre, :control; lb=[-1, -1], ub=[1, 1])
    constraint!(pre, :variable; lb=1, ub=10, label=:duration)   # slower is always cheaper
    P = e[:, 2] * e[:, 2]'
    constraint!(pre, :point; f=Expectation(P), time="half", ub=0.5, label=:middle)
    objective!(
        pre,
        :min;
        mayer=TransferInfidelity(e[:, 3]),
        input=(t, u, v) -> 0.1 * (u[1]^2 + u[2]^2),
    )
    time_dependence!(pre; autonomous=true)
    return TestProblem(
        :state_transfer,
        pre,
        (
            state_dimension=3,
            control_dimension=2,
            variable_dimension=1,
            site_dimensions=[3],
            site_count=1,
            state_count=1,
            state_shape=:state,
            initial_state=ComplexF64[1, 0, 0],
            locality=1,
            has_free_final_time=true,
            final_time_index=1,
            has_mayer_cost=true,
            has_input_cost=true,
            is_autonomous=true,
            dim_control_constraints_box=2,
            dim_variable_constraints_box=1,
        ),
    )
end

# a chain of four spins, with time-dependent couplings and one control for each spin
function spin_chain()
    p = 4
    X, Y, Z = spin_matrices(2)
    pre = PreModel()
    time!(pre; t0=0, tf=1)
    quantum_state!(pre, fill(2, p), :state, "ψ")
    control!(pre, p)
    initial_state!(pre, basis_state(fill(2, p), zeros(Int, p)))
    for a in 1:(p - 1)
        bond = kron(X, X) + kron(Y, Y) + kron(Z, Z)
        hamiltonian_term!(pre, (a, a + 1), bond, (t, u, v) -> 1 + cos(a * t); uses=:time)
    end
    for a in 1:p
        hamiltonian_term!(pre, a, X, (t, u, v) -> u[a]; uses=:control)
    end
    objective!(pre, :min; mayer=TransferInfidelity(basis_state(fill(2, p), ones(Int, p))))
    time_dependence!(pre; autonomous=false)
    return TestProblem(
        :spin_chain,
        pre,
        (
            state_dimension=16,
            control_dimension=4,
            site_dimensions=[2, 2, 2, 2],
            site_count=4,
            state_count=1,
            state_shape=:state,
            locality=2,
            is_autonomous=false,
            constraint_kinds=(),
        ),
    )
end

const _PROBLEMS = (
    two_spin_gate=two_spin_gate, state_transfer=state_transfer, spin_chain=spin_chain
)

"""
$(TYPEDSIGNATURES)

The names of the quantum test problems.
"""
problems() = collect(keys(_PROBLEMS))

"""
$(TYPEDSIGNATURES)

A fresh instance of the quantum test problem `name`, a `TestProblem`.
"""
function problem(name::Symbol)
    haskey(_PROBLEMS, name) || throw(
        IncorrectArgument(
            "unknown test problem :$name";
            suggestion="see QuantumTestKit.problems()",
            context="QuantumTestKit.problem",
        ),
    )
    return _PROBLEMS[name]()
end

# ---------------------------------------------------------------------------------------
# Methods of the checkers
# ---------------------------------------------------------------------------------------

function getter_modules(::quModel)
    Quantum = parentmodule(@__MODULE__)
    return (parentmodule(Quantum), Quantum)
end

state_sample(qu::quModel, a) = initial_state(qu)        # columns of norm 1

function sample_arguments(::InputShape, ocp::AbstractModel)
    s = _samples(ocp)
    return (s.t, s.u, s.v, s.e...)
end
function sample_arguments(::StaticShape, ocp::AbstractModel)
    s = _samples(ocp)
    return (s.v, s.e...)
end
function sample_arguments(::PointShape, ocp::AbstractModel)
    s = _samples(ocp)
    return (s.xf, s.v, s.e...)
end

term_callback(t::InputCostTerm) = (t.l, InputShape())
_term_name(::InputCostTerm, i) = "integral cost on the control"

function block_callbacks(b::PointBlock)
    return [
        ("constraint :$l", b.functions[l], length(r), PointShape()) for (l, r) in b.rows
    ]
end

# the functions of the problem are the coefficients
function check_dynamics!(issues, qu::quModel, (t, q, args...))
    names = (:time, :control, :variable, keys(extension_arguments(qu))...)
    for term in hamiltonian_terms(qu)
        a = term.coefficient
        a isa Real && continue
        what = "coefficient of the term :$(term.label)"
        _try(issues, what, () -> a(t, args...) isa Real || _not_real(issues, what)) &&
            _check_uses(issues, what, term, names, (t, args...))
    end
    return nothing
end

# An argument that `uses` does not give is changed: the value must stay the same.
function _check_uses(issues, what, term, names, point)
    a = term.coefficient
    value = a(point...)
    for (i, k) in enumerate(names)
        (k in term.uses || isnothing(point[i])) && continue
        other = ntuple(j -> j == i ? _other(point[j]) : point[j], length(point))
        same = try
            isequal(a(other...), value)
        catch
            true        # not defined there: nothing is known
        end
        same || push!(
            issues,
            Issue(
                "$what depends on :$k, which is not in its uses";
                suggestion="add :$k to uses",
                context="check_conventions",
            ),
        )
    end
    return nothing
end
_other(x::Real) = x / 2 + 0.1
_other(x::AbstractVector) = [x[i] / 2 + 0.1 / i for i in eachindex(x)]     # distinct entries
function _not_real(issues, what)
    reason = "$what does not return a real number"
    return push!(issues, Issue(reason; context="check_conventions"))
end

end # module
