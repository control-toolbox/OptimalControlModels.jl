"""
Resolution of the names of a quantum problem: operators, entries of the state, interior times, and
the functions made from the statements.
"""
module QuantumResolution

using DocStringExtensions: TYPEDSIGNATURES
using ..Basics
using ..Arguments
using ..Schrodinger
using ..QuantumSetters: OperatorTable
using ..Syntax: EndPoints, PathPoint, Site
using ..QuantumSyntax: OnePoint
using ..Resolution: Resolution, NameTable
using ..Resolution:
    @statement_function,
    fail_resolution,
    length_error,
    meaning_of,
    scalar_value,
    time_variable_name
using ..Resolution:
    Resolution,
    write_values!,
    array_size,
    automatic_meanings!,
    checked_values,
    declared_meanings!,
    has_entries,
    has_interior_times,
    implicit_component,
    misplaced,
    part_lookup,
    part_meaning

export joined_operators
export InputFunction, InputValue, FactorValue, StaticFunction, PointFunction

# ---------------------------------------------------------------------------------------
# Names
# ---------------------------------------------------------------------------------------

# the state is an array, whose entries can be too many to be listed
function Resolution.declared_meanings!(names, what::Symbol, a::QuantumState)
    for (i, c) in enumerate(something(a.entries, String[]))
        names[Symbol(c)] = (what, i)
    end
    names[Symbol(name(a))] = (what, 0)
    return nothing
end
Resolution.automatic_meanings!(names, what::Symbol, ::QuantumState) = nothing

function Resolution.implicit_component(a::QuantumState{:state}, n::Symbol)
    base, i = _numbered(string(n))
    (isnothing(i) || base != name(a)) && return nothing
    return 1 ≤ i ≤ dimension(a) ? i : nothing
end

Resolution.array_size(a::QuantumState) = state_size(a)
Resolution.has_interior_times(::QuantumState) = true
Resolution.has_entries(::QuantumState) = true

# `Z₂`, for an operator `Z`, is `(:operator, 2)`, whether the site exists or not
function Resolution.part_lookup(t::OperatorTable, n::Symbol)
    haskey(t.sources, n) && return (:operator, 0)
    base, i = _numbered(string(n))
    return !isnothing(i) && haskey(t.sources, Symbol(base)) ? (:operator, i) : nothing
end

# with the matrix or the function given, since the terms of the Hamiltonian were made with it
function Resolution.part_meaning(t::OperatorTable, n::Symbol)
    m = part_lookup(t, n)
    isnothing(m) && return nothing
    return (m, t.sources[m[2] == 0 ? n : Symbol(_numbered(string(n))[1])])
end

function Resolution.misplaced(::Val{:operator}, tab, s::Site)
    x = isnothing(tab.state) ? "x" : name(tab.state)
    return fail_resolution(
        "`$(s.name)` is an operator, and operators stand in the Hamiltonian, or in the second argument of `expectation`";
        suggestion="write `expectation($x($(time_variable_name(tab))), P)`, where `P` is made of operators, with the sums inside, or write `\$$(s.name)` for a value of yours with this name",
    )
end

# `ψ₁₂` or `ψ12` as `("ψ", 12)`; the digits are all of one kind, and do not start with 0
function _numbered(s::String)
    chars = collect(s)
    for zero in ('0', '₀')
        k = findlast(c -> !(zero ≤ c ≤ zero + 9), chars)
        (isnothing(k) || k == length(chars) || length(chars) - k > 18) && continue
        (chars[k + 1] == zero && length(chars) > k + 1) && return s, nothing
        return String(chars[1:k]),
        foldl((i, c) -> 10i + (c - zero), chars[(k + 1):end]; init=0)
    end
    return s, nothing
end

"""
$(TYPEDSIGNATURES)

The operators on sites that are joined in the name `n`, as `["Z₁", "X₂"]` for `Z₁X₂`, or
`nothing`.
"""
function joined_operators(tab::NameTable, n::Symbol)
    any(p -> p isa OperatorTable, tab.parts) || return nothing
    is_digit(c) = '0' ≤ c ≤ '9' || '₀' ≤ c ≤ '₉'
    pieces, letters, digits = String[], "", ""
    for c in string(n)
        if is_digit(c)
            digits *= c
        else
            if !isempty(digits)
                push!(pieces, letters * digits)
                letters, digits = "", ""
            end
            letters *= c
        end
    end
    push!(pieces, letters * digits)
    ok = all(p -> meaning_of(tab, Symbol(p))[1] === :operator, pieces) && !isempty(digits)
    return ok && length(pieces) > 1 ? pieces : nothing
end

# ---------------------------------------------------------------------------------------
# Functions
# ---------------------------------------------------------------------------------------

@statement_function InputFunction "Function without the state, in place: `c!(r, t, u, v)`."
@statement_function InputValue "Function without the state, with a scalar value: `l(t, u, v)`."
@statement_function FactorValue "Factor of a coefficient of the Hamiltonian: `a(t, u, v)`, which can be an array."
@statement_function StaticFunction "Function of the variable, in place: `h!(r, v)`."
@statement_function PointFunction "Function of the state at one instant, in place: `d!(r, q, v)`."

@inline function (p::InputFunction{W})(r, t, u, v, ext...) where {W}
    return write_values!(r, p.f(p.s, PathPoint(t, nothing, u, v)), Val(W))
end
@inline function (p::InputValue{W})(t, u, v, ext...) where {W}
    return scalar_value(p.f(p.s, PathPoint(t, nothing, u, v)), Val(W))
end
# not a cost: in `u(t)' * u(t) * X₁`, each factor is an array, and the product a number
@inline (p::FactorValue)(t, u, v, ext...) = p.f(p.s, PathPoint(t, nothing, u, v))
@inline function (p::StaticFunction{W})(r, v, ext...) where {W}
    return write_values!(r, p.f(p.s, EndPoints(nothing, nothing, v)), Val(W))
end
@inline function (p::PointFunction{W})(r, q, v, ext...) where {W}
    return write_values!(r, p.f(p.s, OnePoint(q, v)), Val(W))
end

# The captured expression of a quantum problem: a complex value is an error, also when its
# imaginary part is zero, since the conversion to a real number would hide a mistake.
struct RealValued{W,F}
    f::F
end
function Resolution.checked_values(::QuantumState, f, statement::Symbol)
    return RealValued{statement,typeof(f)}(f)
end
@inline (g::RealValued{W})(s, z) where {W} = _real(g.f(s, z), Val(W))
@inline _real(y::Real, w) = y
@inline _real(y::Tuple, w) = map(a -> _real(a, w), y)
@inline _real(y::AbstractArray{<:Real}, w) = y
@inline _real(y, w) = _is_real(y) ? y : _complex_error(w)
_is_real(y) = !(y isa Number)
_is_real(y::AbstractArray) = all(a -> a isa Real, y)
@noinline function _complex_error(::Val{W}) where {W}
    throw(
        IncorrectArgument(
            "`$W`: the value is complex";
            suggestion="write `real(…)`, `imag(…)` or `abs2(…)`",
            context="abstract syntax",
        ),
    )
end

# An equality between complex values for all times: the real parts, then the imaginary parts
struct ComplexParts{F}
    f::F
end
struct Parts{Y}
    y::Y
end
@inline (g::ComplexParts)(s, z) = Parts(g.f(s, z))
@inline function Resolution.write_values!(r, p::Parts, w)
    k = length(p.y)
    length(r) == 2k || length_error(length(r), 2k, w)
    for (i, z) in enumerate(p.y)
        r[firstindex(r) + i - 1] = real(z)
        r[firstindex(r) + k + i - 1] = imag(z)
    end
    return nothing
end

end # module
