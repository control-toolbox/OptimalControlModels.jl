"""
Functionals of a quantum state: infidelity of a gate, infidelity of a transfer between states,
expectation of an operator. They are objects, so that a consumer can recognise them by their types. Also the
integral cost without the state.
"""
module Functionals

using DocStringExtensions: TYPEDEF, TYPEDFIELDS, TYPEDSIGNATURES
using LinearAlgebra: UniformScaling, norm
using ..Basics
using ..Basics: Basics, map_callback, map_functions, reads_time
using ..Arguments
using ..Operators
using ..Operators: _list
using ..Objective
using ..Objective: Objective, cost_term, is_cost, term_issues
using ..Constraints
using ..Constraints: Constraints, check_function
using ..Schrodinger
using ..Schrodinger: LocalMatrix, _size_text, check_norms, hermitian, row_product

export AbstractFunctional, GateInfidelity, TransferInfidelity, Expectation
export gate_infidelity, transfer_infidelity, expectation, functional_issues
export InputCostTerm

"""
$(TYPEDEF)

Abstract type of the functionals of a quantum state: objects `F(q)` with a real value, which can
be given as a cost or as the function of a `:point` constraint. They are data of the problem,
not functions of the user: `map_functions` leaves them unchanged.
"""
abstract type AbstractFunctional end

Basics.map_callback(w, F::AbstractFunctional) = F

# As a Mayer cost, `g(q0, qf, v, e...)`. The second argument of an integrand
# `f0(t, q, u, v, e...)` is the state as well.
(F::AbstractFunctional)(_, q, _, args::Vararg{Any,N}) where {N} = F(q)

Basics.reads_time(::AbstractFunctional) = false

# ---------------------------------------------------------------------------------------
# Values
# ---------------------------------------------------------------------------------------

# Errors that a kernel may reach: lazy, as in `Schrodinger`
@inline function _check_same_size(q, V, context)
    size(q) == size(V) || _wrong_size(size(q), size(V), context)
    return nothing
end
@noinline _wrong_size(sq, sV, ::Val{C}) where {C} = throw(
    DimensionMismatch(
        LazyString(C, ": the state has size ", sq, ", and the target has size ", sV)
    ),
)

# No `repr` of the symbol in the message: `juliac --trim=safe` refuses it, and with it every
# call of `gate_infidelity`.
function _check_phase(phase::Symbol, context)
    phase in (:free, :fixed) || throw(
        IncorrectArgument("phase is :$phase"; suggestion="use :free or :fixed", context)
    )
    return nothing
end

@inline function _check_same_size(q, V::UniformScaling, context)
    (isone(V.λ) && q isa AbstractMatrix && size(q, 1) == size(q, 2)) ||
        _not_square(size(q), V.λ, context)
    return nothing
end
@noinline _not_square(sq, λ, ::Val{C}) where {C} = throw(
    DimensionMismatch(
        LazyString(
            C,
            ": the target is λI with λ = ",
            λ,
            ", and the state has size ",
            sq,
            "; only `I` is accepted, for a square matrix",
        ),
    ),
)

# the Hermitian product of the columns c
_overlap(::UniformScaling, q, c) = q[c, c]
function _overlap(V, q, c)
    z = zero(eltype(V)) * zero(eltype(q))
    for i in axes(q, 1)
        z += conj(V[i, c]) * q[i, c]
    end
    return z
end

"""
$(TYPEDSIGNATURES)

The infidelity of the state `q`, with ``k`` columns, with respect to the target `V`, of the same
size: ``1 - \\lvert\\mathrm{Tr}(V^* q)\\rvert^2/k^2`` with `phase=:free`, where the global phase
does not matter, and ``1 - \\mathrm{Re}\\,\\mathrm{Tr}(V^* q)/k`` with `phase=:fixed`. See
`GateInfidelity`.
"""
function gate_infidelity(
    q::AbstractVecOrMat, V::Union{AbstractVecOrMat,UniformScaling}; phase::Symbol=:free
)
    _check_phase(phase, "gate_infidelity")
    _check_same_size(q, V, Val(:gate_infidelity))
    k = size(q, 2)
    z = sum(c -> _overlap(V, q, c), 1:k)
    return phase === :free ? 1 - abs2(z) / k^2 : 1 - real(z) / k
end

"""
$(TYPEDSIGNATURES)

The infidelity of the transfer to the columns ``\\varphi_c`` of `Φ`:
``1 - \\frac{1}{k}\\sum_c \\lvert\\langle\\varphi_c, q_c\\rangle\\rvert^2``, where `q` has ``k``
columns. The phase of each column does not matter. See `TransferInfidelity`.
"""
function transfer_infidelity(q::AbstractVecOrMat, Φ::Union{AbstractVecOrMat,UniformScaling})
    _check_same_size(q, Φ, Val(:transfer_infidelity))
    k = size(q, 2)
    return 1 - sum(c -> abs2(_overlap(Φ, q, c)), 1:k) / k
end

"""
$(TYPEDSIGNATURES)

The mean over the ``k`` columns of `q` of ``\\langle q_c, P\\,q_c\\rangle``, where `P` is a
Hermitian matrix or a local operator. Each call checks `P`: for many calls, make `F = Expectation(P)`
once, and call `F(q)`, or `expectation(q, F)`. See `Expectation`.
"""
function expectation(q::AbstractVecOrMat, P::AbstractMatrix)
    ctx, n = "expectation", size(q, 1)
    size(P) == (n, n) || _wrong_dimension(size(P), n, Val(:expectation))
    _is_hermitian(P) || _not_hermitian(ctx)
    x = zero(real(eltype(P))) * zero(real(eltype(q)))
    for c in axes(q, 2), j in 1:n
        z = zero(eltype(P)) * zero(eltype(q))
        for i in 1:n
            z += conj(q[i, c]) * P[i, j]
        end
        x += real(z * q[j, c])
    end
    return x / size(q, 2)
end
expectation(q::AbstractVecOrMat, P::LocalOperator) = Expectation(P)(q)

# the tolerance is that of the terms of a Hamiltonian, without allocation
function _is_hermitian(P)
    s = d = abs2(zero(eltype(P)))
    for j in axes(P, 2), i in axes(P, 1)
        s += abs2(P[i, j])
        d += abs2(P[i, j] - conj(P[j, i]))
    end
    return d ≤ (100 * eps(float(typeof(s))))^2 * s
end
@noinline _not_hermitian(context) = throw(
    IncorrectArgument(
        "the matrix is not Hermitian";
        suggestion="check the matrix, or add its adjoint",
        context,
    ),
)
@noinline _wrong_dimension(sP, n, ::Val{C}) where {C} = throw(
    DimensionMismatch(
        LazyString(C, ": the operator has size ", sP, ", and the state has ", n, " rows"),
    ),
)

# ---------------------------------------------------------------------------------------
# Objects
# ---------------------------------------------------------------------------------------

function _target(V, context)
    V isa AbstractVecOrMat{<:Number} || throw(
        IncorrectArgument(
            "the target must be a vector or a matrix of numbers, got a $(typeof(V))";
            suggestion=V isa UniformScaling ? "write `Matrix(I, n, n)`" : nothing,
            context,
        ),
    )
    isempty(V) && throw(
        IncorrectArgument(
            "the target is empty"; suggestion="give a nonempty target", context
        ),
    )
    C = complex(float(eltype(V)))
    A = Array{C}(V) .+ zero(C)                 # no -0.0: equal targets have the same hash
    check_norms(A, "the target", context)
    return A
end

"""
$(TYPEDEF)

The functional ``F(q) = 1 - \\lvert\\mathrm{Tr}(V^* q)\\rvert^2/k^2``, or
``1 - \\mathrm{Re}\\,\\mathrm{Tr}(V^* q)/k`` with `phase=:fixed`, where ``k`` is the number of
columns of the state: `GateInfidelity(V; phase=:free)`. `V` has the size of the state, and its
columns have norm 1.

`F(q)` is its value. It is also a Mayer cost, `F(q0, qf, v) = F(qf)`, and can be the function of
a `:point` constraint.

$(TYPEDFIELDS)
"""
struct GateInfidelity{A<:Array{<:Complex}} <: AbstractFunctional
    "the target (do not mutate it)"
    target::A
    "`:free` or `:fixed`"
    phase::Symbol
    function GateInfidelity(V; phase::Symbol=:free)
        _check_phase(phase, "GateInfidelity")
        A = _target(V, "GateInfidelity")
        return new{typeof(A)}(A, phase)
    end
end
(F::GateInfidelity)(q) = gate_infidelity(q, F.target; phase=F.phase)

"""
$(TYPEDEF)

The functional ``F(q) = 1 - \\frac{1}{k}\\sum_c \\lvert\\langle\\varphi_c, q_c\\rangle\\rvert^2``,
where ``\\varphi_c`` are the ``k`` columns of `Φ`: `TransferInfidelity(Φ)`. `Φ` has the size of the
state, and its columns have norm 1. It is used as `GateInfidelity`.

$(TYPEDFIELDS)
"""
struct TransferInfidelity{A<:Array{<:Complex}} <: AbstractFunctional
    "the target (do not mutate it)"
    target::A
    function TransferInfidelity(Φ)
        A = _target(Φ, "TransferInfidelity")
        return new{typeof(A)}(A)
    end
end
(F::TransferInfidelity)(q) = transfer_infidelity(q, F.target)

"""
$(TYPEDEF)

The functional ``F(q) = \\frac{1}{k}\\sum_c \\langle q_c, P\\,q_c\\rangle``, where ``q_c`` are the
``k`` columns of the state: `Expectation(P)`, with `P` a Hermitian matrix or a local operator,
whose full matrix is then not formed. It is used as `GateInfidelity`.

$(TYPEDFIELDS)
"""
struct Expectation{O<:Union{Matrix{<:Complex},LocalOperator},T} <: AbstractFunctional
    "the operator (do not mutate it)"
    operator::O
    "internal: its parts, ready to be applied"
    matrices::Vector{LocalMatrix{T}}
    function Expectation(P::AbstractMatrix{<:Number})
        ctx = "Expectation"
        n = size(P, 1)
        (size(P, 2) == n && n ≥ 1) || throw(
            IncorrectArgument(
                "the operator is $(_size_text(size(P)))";
                suggestion="give a square matrix",
                context=ctx,
            ),
        )
        A = hermitian(P, "the matrix", "check the matrix, or add its adjoint", ctx)
        T = real(eltype(A))
        return new{typeof(A),T}(A, [LocalMatrix(A, [1], [n])])
    end
    function Expectation(P::LocalOperator{Complex{T}}) where {T}
        scale = maximum(norm ∘ last, P.parts; init=zero(T))
        parts = map(P.parts) do (s, M)
            what = isempty(s) ? "the part on no site" : "the part on sites $(_list(s))"
            fix = "check the operator, or add its adjoint"
            return copy(s) => hermitian(M, what, fix, "Expectation"; scale)
        end
        Q = LocalOperator{Complex{T}}(copy(P.dims), parts)
        ms = LocalMatrix{T}[LocalMatrix(M, s, Q.dims) for (s, M) in parts]
        return new{typeof(Q),T}(Q, ms)
    end
    function Expectation(P)
        return throw(
            IncorrectArgument(
                "the operator must be a matrix of numbers or a local operator, got a $(typeof(P))";
                got="a $(typeof(P))",
                suggestion="give a matrix of numbers or a local operator",
                context="Expectation",
            ),
        )
    end
end

_dimension(P::Matrix) = size(P, 1)
_dimension(P::LocalOperator) = prod(P.dims)

function (F::Expectation{O,T})(q) where {O,T}
    n = _dimension(F.operator)
    size(q, 1) == n || _wrong_dimension((n, n), size(q, 1), Val(:Expectation))
    x = zero(T) * zero(real(eltype(q)))
    for M in F.matrices, c in axes(q, 2), i in 1:n
        x += real(conj(q[i, c]) * row_product(M, q, i, c))
    end
    return x / size(q, 2)
end

expectation(q::AbstractVecOrMat, F::Expectation) = F(q)

# Equal by value, unlike the functions written by hand
_value(F::GateInfidelity) = (F.target, F.phase)
_value(F::TransferInfidelity) = (F.target,)
_value(F::Expectation) = (F.operator,)
const _Functional = Union{GateInfidelity,TransferInfidelity,Expectation}
function Base.:(==)(a::_Functional, b::_Functional)
    return nameof(typeof(a)) === nameof(typeof(b)) && isequal(_value(a), _value(b))
end
Base.hash(F::_Functional, h::UInt) = hash(_value(F), hash(nameof(typeof(F)), h))

# ---------------------------------------------------------------------------------------
# Consistency with the state
# ---------------------------------------------------------------------------------------

_array_size(a::QuantumState) = state_size(a)
# a real state of dimension 1 is a number
_array_size(a::AbstractArgument) = dimension(a) == 1 ? () : (dimension(a),)

"""
    functional_issues(F, a, what)

Inconsistencies of the functional `F` with the state `a`, as a vector of `Issue`; `what` says
where `F` is, for the message. Without a method for the type of `F`: none.
"""
functional_issues(::AbstractFunctional, a, what) = Issue[]
function functional_issues(
    F::Union{GateInfidelity,TransferInfidelity}, a::AbstractArgument, what::String
)
    s, n = size(F.target), _array_size(a)
    s == n && return Issue[]
    return _issue(what, "the target is $(_size_text(s)), and the state $(_size_text(n))")
end
function functional_issues(F::Expectation, a::AbstractArgument, what::String)
    reason = operator_reason(F, a)
    return isnothing(reason) ? Issue[] : _issue(what, reason)
end
"Why the operator of an `Expectation` does not fit the state `a`, or `nothing`."
function operator_reason(F::Expectation, a::AbstractArgument)
    P, n = F.operator, dimension(a)
    if P isa LocalOperator && a isa QuantumState
        P.dims == a.dims && return nothing
        return "the operator is on sites of dimensions $(_list(P.dims)), and the state on sites of dimensions $(_list(a.dims))"
    end
    k = _dimension(P)
    return k == n ? nothing : "the operator is $k × $k, and the state has $n rows"
end
function _issue(what, reason)
    suggestion = "declare it again with the size of the state"
    return [Issue("$what: $reason"; suggestion, context="functionals")]
end

# ---------------------------------------------------------------------------------------
# Costs and constraints
# ---------------------------------------------------------------------------------------

function Objective.term_issues(t::MayerTerm{<:AbstractFunctional}, a::AbstractArgument)
    return functional_issues(t.g, a, "the Mayer cost")
end
function Objective.term_issues(t::LagrangeTerm{<:AbstractFunctional}, a::AbstractArgument)
    return functional_issues(t.f0, a, "the Lagrange cost")
end

# a functional writes into nothing
function Constraints.check_function(
    kind::AbstractNonlinearKind, f::AbstractFunctional, pre, ctx
)
    return throw(
        IncorrectArgument(
            "f is a functional of the state, and a constraint of kind :$(kind_symbol(kind)) needs a function that writes into its first argument";
            suggestion=if pre.state isa StateArgument
                "write a function that calls the functional"
            else
                "use the kind :point, for the state at one time point, or write a function"
            end,
            context=ctx,
        ),
    )
end

"""
$(TYPEDEF)

Integral cost without the state, ``\\int \\ell(t, u, v)\\,\\mathrm{d}t``, scalar value, for a
quantum problem. It is separate from the Lagrange term, since it does not
contain the state.

$(TYPEDFIELDS)
"""
struct InputCostTerm{F} <: AbstractObjectiveTerm
    "integrand `l(t, u, v)`"
    l::F
    function InputCostTerm(l::F) where {F}
        l isa AbstractFunctional && throw(
            IncorrectArgument(
                "the integral cost on the control is a functional of the state";
                suggestion="give a function of (t, u, v), or use lagrange",
                context="InputCostTerm",
            ),
        )
        return new{F}(l)
    end
end

Basics.map_functions(w, t::InputCostTerm) = InputCostTerm(w(t.l))
Base.:(==)(a::InputCostTerm, b::InputCostTerm) = a.l === b.l || isequal(a.l, b.l)
Base.hash(t::InputCostTerm, h::UInt) = hash(t.l, hash(:InputCostTerm, h))

# the keyword `input` of `objective!`
Objective.is_cost(::Val{:input}) = true
Objective.cost_term(::Val{:input}, f) = InputCostTerm(f)

function Objective.term_issues(::InputCostTerm, ::StateArgument)
    return [
        Issue(
            "the cost has an integral given by the keyword input, and the state is real";
            suggestion="give it with lagrange, as a function of (t, x, u, v), or declare the state with quantum_state!(...; replace=true)",
            context="objective",
        ),
    ]
end

end # module
