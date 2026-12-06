"""
Dynamics forms: full dynamics, and partial dynamics given piece by piece on ranges of
rows, assembled at build into one in-place function.
"""
module Dynamics

using DocStringExtensions
using ..Basics

export AbstractDynamics, FullDynamics, PartialDynamics, Stacked
export dynamics_parts, assemble_dynamics, dynamics_issues

"""
$(TYPEDEF)

In-place function stacking in-place pieces: `s(buf, args...)` calls each piece `fs[k]`
on `view(buf, ranges[k])` with the same `args`. Ranges and functions are tuples, so the
call is type-stable and does not allocate. Used for partial dynamics and for the
nonlinear constraints of a kind.

$(TYPEDFIELDS)
"""
struct Stacked{R<:Tuple,F<:Tuple}
    "ranges of rows, one per piece"
    ranges::R
    "in-place functions, one per piece"
    fs::F
end

# `Vararg{Any,N}` forces specialisation on the arguments, which a plain `args...` only
# passed through would not get, and which the absence of allocation needs.
@inline _call_pieces(::Tuple{}, ::Tuple{}, buf, args::Vararg{Any,N}) where {N} = nothing
@inline function _call_pieces(ranges::Tuple, fs::Tuple, buf, args::Vararg{Any,N}) where {N}
    first(fs)(view(buf, first(ranges)), args...)
    return _call_pieces(Base.tail(ranges), Base.tail(fs), buf, args...)
end

(s::Stacked)(buf, args::Vararg{Any,N}) where {N} = _call_pieces(s.ranges, s.fs, buf, args...)

"""
$(TYPEDEF)

Abstract type of the dynamics forms. A form implements `dynamics_parts`,
`assemble_dynamics` and `dynamics_issues`; new forms (implicit dynamics, for example)
are new subtypes.
"""
abstract type AbstractDynamics end

"""
$(TYPEDEF)

Dynamics given by one in-place function `f!(dx, t, x, u, v)` on all rows.

$(TYPEDFIELDS)
"""
struct FullDynamics{F} <: AbstractDynamics
    "in-place function"
    f!::F
end

"""
$(TYPEDEF)

Dynamics given by pieces `rg => f!`, each writing the rows `rg`. The pieces must tile
`1:n` at build.

$(TYPEDFIELDS)
"""
struct PartialDynamics <: AbstractDynamics
    "pieces, in declaration order"
    parts::Vector{Pair{UnitRange{Int},Any}}
end
PartialDynamics() = PartialDynamics(Pair{UnitRange{Int},Any}[])

"""
$(TYPEDSIGNATURES)

Pieces of the dynamics, as a vector of `rg => f!` pairs, for a state of dimension `n`.
"""
dynamics_parts(d::FullDynamics, n::Integer) = Pair{UnitRange{Int},Any}[(1:n) => d.f!]
dynamics_parts(d::PartialDynamics, n::Integer) = copy(d.parts)

"""
$(TYPEDSIGNATURES)

In-place function on `1:n` assembled from the dynamics. For a partial definition, the
pieces must tile `1:n` (`dynamics_issues` empty); this is not checked again here.
"""
assemble_dynamics(d::FullDynamics, n::Integer) = d.f!
function assemble_dynamics(d::PartialDynamics, n::Integer)
    parts = sort(d.parts; by=first ∘ first)
    return Stacked(Tuple(first.(parts)), Tuple(last.(parts)))
end

"""
$(TYPEDSIGNATURES)

Inconsistencies of the dynamics for a state of dimension `n`.
"""
function dynamics_issues(d::FullDynamics, n::Integer)
    return Issue[]
end
function dynamics_issues(d::PartialDynamics, n::Integer)
    issues = Issue[]
    covered = zeros(Int, n)
    for (rg, _) in d.parts
        if isempty(rg)
            push!(issues, Issue("dynamics piece on the empty range $rg"; suggestion="remove it", context="dynamics"))
            continue
        end
        if first(rg) < 1 || last(rg) > n
            push!(
                issues,
                Issue(
                    "dynamics piece on rows $rg is outside 1:$n";
                    suggestion="declare a piece inside 1:$n with dynamics!(pre, rg, f!; replace=true), which drops the pieces outside, or redefine the whole dynamics with dynamics!(pre, f!; replace=true)",
                    context="dynamics",
                ),
            )
            continue
        end
        covered[rg] .+= 1
    end
    missing_rows = findall(==(0), covered)
    isempty(missing_rows) || push!(
        issues,
        Issue(
            "dynamics rows $(missing_rows) are not defined";
            suggestion="add pieces with dynamics!(pre, rg, f!) so that they cover 1:$n",
            context="dynamics",
        ),
    )
    twice = findall(>(1), covered)
    isempty(twice) || push!(
        issues,
        Issue(
            "dynamics rows $(twice) are defined more than once";
            suggestion="make the pieces disjoint",
            context="dynamics",
        ),
    )
    return issues
end

# Equality and hash compare functions by identity.
Base.:(==)(a::FullDynamics, b::FullDynamics) = a.f! === b.f!
Base.hash(d::FullDynamics, h::UInt) = hash(objectid(d.f!), hash(:FullDynamics, h))
function Base.hash(d::PartialDynamics, h::UInt)
    h = hash(:PartialDynamics, h)
    for (r, f) in d.parts
        h = hash(objectid(f), hash(r, h))
    end
    return h
end
function Base.:(==)(a::PartialDynamics, b::PartialDynamics)
    length(a.parts) == length(b.parts) || return false
    return all(p[1] == q[1] && p[2] === q[2] for (p, q) in zip(a.parts, b.parts))
end

end # module
