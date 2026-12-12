"""
Test problems for the packages that consume quantum models, as those of `TestKit`, whose checkers
(`check_problem`, `check_getters`, `check_round_trip`, `check_conventions`) accept them.

`check_conventions` calls the coefficients of the Hamiltonian at several points, to find an argument
on which they depend and that their `uses` does not give. A dependence that does not show at these
points is missed.
"""
module QuantumTestKit

using Compat: @compat
using DocStringExtensions: TYPEDSIGNATURES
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
using ..Solutions: Solution
using ..TestKit: TestKit, TestProblem, samples, try_check
using ..TestKit:
    TestKit,
    term_name,
    block_callbacks,
    check_dynamics!,
    getter_modules,
    known_initial_state,
    sample_arguments,
    state_sample,
    term_callback

# not exported: `TestKit` exports the same names
@compat public problems, problem, exact_solutions, exact_solution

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

# a rotation of one spin between two given states, with the least energy: the control is constant
function spin_flip()
    X, _, _ = spin_matrices(2)
    pre = PreModel()
    time!(pre; t0=0, tf=1)
    quantum_state!(pre, [2], :state, "ψ")
    control!(pre, 1)
    initial_state!(pre, basis_state([2], [0]))
    hamiltonian_term!(pre, 1, X, (t, u, v) -> u; uses=:control)
    constraint!(pre, :point; equals=-im * basis_state([2], [1]), label=:target)
    objective!(pre, :min; input=(t, u, v) -> u^2 / 2)
    time_dependence!(pre; autonomous=true)
    return TestProblem(
        :spin_flip,
        pre,
        (
            state_dimension=2,
            control_dimension=1,
            site_dimensions=[2],
            state_count=1,
            state_shape=:state,
            initial_state=ComplexF64[1, 0],
            has_mayer_cost=false,
            has_input_cost=true,
            is_autonomous=true,
            constraint_kinds=(:point,),
            constraint_labels=[:target],
        ),
    )
end

const _PROBLEMS = (
    two_spin_gate=two_spin_gate,
    state_transfer=state_transfer,
    spin_chain=spin_chain,
    spin_flip=spin_flip,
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

# the costate follows the equation of the state, p' = -i H p
function _exact_spin_flip()
    qu = build(spin_flip().pre)
    return Solution(
        qu;
        state=t -> [cos(π * t / 2) + 0im, -im * sin(π * t / 2)],
        control=t -> float(π),
        costate=t -> [-2π * sin(π * t / 2) + 0im, -2π * im * cos(π * t / 2)],
        objective=π^2 / 2,
        successful=true,
        multipliers=(point=(equality=[-2π, 0.0, 0.0, 0.0],),),
    )
end

const _EXACT = (spin_flip=_exact_spin_flip,)

"""
$(TYPEDSIGNATURES)

The names of the quantum test problems with an exact solution.
"""
exact_solutions() = collect(keys(_EXACT))

"""
$(TYPEDSIGNATURES)

The exact solution of the quantum test problem `name`, with its costate and multipliers, in
the conventions of the specification. `TestKit.check_solution` checks it.
"""
function exact_solution(name::Symbol)
    haskey(_EXACT, name) || throw(
        IncorrectArgument(
            "no exact solution for :$name";
            suggestion="see QuantumTestKit.exact_solutions()",
            context="QuantumTestKit.exact_solution",
        ),
    )
    return _EXACT[name]()
end

# ---------------------------------------------------------------------------------------
# Methods of the checkers
# ---------------------------------------------------------------------------------------

function TestKit.getter_modules(::quModel)
    Quantum = parentmodule(@__MODULE__)
    return (parentmodule(Quantum), Quantum)
end

TestKit.state_sample(qu::quModel, a) = initial_state(qu)        # columns of norm 1
TestKit.known_initial_state(qu::quModel) = initial_state(qu)

function TestKit.sample_arguments(::InputShape, ocp::AbstractModel)
    s = samples(ocp)
    return (s.t, s.u, s.v, s.e...)
end
function TestKit.sample_arguments(::StaticShape, ocp::AbstractModel)
    s = samples(ocp)
    return (s.v, s.e...)
end
function TestKit.sample_arguments(::PointShape, ocp::AbstractModel)
    s = samples(ocp)
    return (s.xf, s.v, s.e...)
end

TestKit.term_callback(t::InputCostTerm) = (t.l, InputShape())
TestKit.term_name(::InputCostTerm, i) = "integral cost on the control"

function TestKit.block_callbacks(b::PointBlock)
    return [
        ("constraint :$l", b.functions[l], length(r), PointShape()) for (l, r) in b.rows
    ]
end

# the functions of the problem are the coefficients
function TestKit.check_dynamics!(issues, qu::quModel, (t, q, args...))
    names = (:time, :control, :variable, keys(extension_arguments(qu))...)
    for term in hamiltonian_terms(qu)
        a = term.coefficient
        a isa Real && continue
        what = "coefficient of the term :$(term.label)"
        try_check(issues, what, () -> a(t, args...) isa Real || _not_real(issues, what)) &&
            _check_uses(issues, what, qu, term, names, (t, args...))
    end
    return nothing
end

# The arguments that `uses` does not give are changed one by one: the value must stay the same.
# From two points, since a factor such as u₁ - u₂ is zero at the first one.
function _check_uses(issues, what, qu, term, names, point)
    times = _times(qu)
    values(i) = i == 1 ? times : map(s -> _spread(point[i], s), (0.35, 0.8, -0.6))
    second = ntuple(i -> i == 1 ? point[1] : _spread(point[i], 0.7), length(point))
    for (i, k) in enumerate(names)
        (k in term.uses || isnothing(point[i])) && continue
        any(p -> _depends(term.coefficient, p, i, values(i)), (point, second)) || continue
        push!(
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

function _depends(a, point, i, values)
    ref = try
        a(point...)
    catch
        return false        # not defined at this point: nothing is known
    end
    return any(values) do x
        try
            !_same(a(Base.setindex(point, x, i)...), ref)
        catch
            true            # defined or not according to this argument
        end
    end
end
_same(x, y) = isequal(x, y)
_same(x::Number, y::Number) = isapprox(x, y; rtol=1e-10, atol=1e-12, nans=true)

# distinct entries
_spread(::Nothing, s) = nothing
_spread(::Real, s) = s
_spread(x::AbstractVector, s) = [s / i for i in eachindex(x)]

# in the time interval when it is fixed
function _times(qu)
    fixed = has_fixed_initial_time(qu) && has_fixed_final_time(qu)
    t0, tf = fixed ? (initial_time(qu), final_time(qu)) : (0.0, 1.0)
    return ntuple(i -> t0 + (i - 0.6) / 8 * (tf - t0), 8)
end

function _not_real(issues, what)
    reason = "$what does not return a real number"
    return push!(issues, Issue(reason; context="check_conventions"))
end

end # module
