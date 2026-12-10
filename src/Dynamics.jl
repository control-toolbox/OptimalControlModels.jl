"""
Dynamics forms: full dynamics, and partial dynamics given piece by piece on sets of
rows, assembled at build into one in-place function.
"""
module Dynamics

using DocStringExtensions: TYPEDEF, TYPEDFIELDS, TYPEDSIGNATURES
using ..Basics

export AbstractDynamics, FullDynamics, PartialDynamics, Stacked
export dynamics_parts, assemble_dynamics, dynamics_issues
using ..Basics: Basics, map_functions

"""
$(TYPEDEF)

In-place function stacking in-place pieces: `s(buf, args...)` calls each piece `fs[k]`
on `view(buf, ranges[k])` with the same `args`. Ranges and functions are tuples, so the
call is type-stable and does not allocate. Used for partial dynamics and for the
nonlinear constraints of a kind.

$(TYPEDFIELDS)
"""
struct Stacked{R<:Tuple,F<:Tuple}
    "rows of the pieces: ranges, or vectors when they are not consecutive"
    ranges::R
    "in-place functions, one per piece"
    fs::F
    function Stacked(ranges::R, fs::F) where {R<:Tuple,F<:Tuple}
        length(ranges) == length(fs) || throw(
            IncorrectArgument(
                "$(length(ranges)) ranges for $(length(fs)) functions";
                got="$(length(ranges)) ranges",
                expected="$(length(fs)) ranges",
                suggestion="give one range of rows per function",
                context="Stacked",
            ),
        )
        return new{R,F}(ranges, fs)
    end
end

# The calls are unrolled: a recursion on `Base.tail` stops being inlined beyond 32
# pieces, and then allocates and compiles slowly. `Vararg{Any,K}` forces specialisation
# on the arguments, which a plain `args...` only passed through would not get.
@generated function (s::Stacked{R,F})(buf, args::Vararg{Any,K}) where {R,F,K}
    calls = [:(s.fs[$k](view(buf, s.ranges[$k]), args...)) for k in 1:fieldcount(F)]
    return quote
        $(calls...)
        return nothing
    end
end

"""
$(TYPEDEF)

Abstract type of the dynamics forms. A form implements `dynamics_parts`,
`assemble_dynamics`, `dynamics_issues` and `map_functions`; new forms (implicit dynamics, for example)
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

# Rows of a piece: a range when they are consecutive (the common case), a vector otherwise.
const Rows = Union{UnitRange{Int},Vector{Int}}

_rows(i::Integer) = Int(i):Int(i)
_rows(r::AbstractUnitRange{<:Integer}) = Int(first(r)):Int(last(r))
function _rows(r::AbstractVector{<:Integer})
    v = collect(Int, r)     # a copy: the caller's vector is not shared
    isempty(v) && return 1:0
    return all(==(1), diff(v)) ? (first(v):last(v)) : v
end

"""
$(TYPEDEF)

Dynamics given by pieces `rg => f!`, each writing the rows `rg`: a unit range, or a vector
of distinct rows in any order when they are not consecutive. The pieces must tile `1:n` at
build.

$(TYPEDFIELDS)
"""
struct PartialDynamics <: AbstractDynamics
    "pieces, in declaration order"
    parts::Vector{Pair{Rows,Any}}
    function PartialDynamics(parts=())
        return new(Pair{Rows,Any}[_rows(rg) => f for (rg, f) in parts])   # rows copied
    end
end

Basics.map_functions(w, d::FullDynamics) = FullDynamics(w(d.f!))
function Basics.map_functions(w, d::PartialDynamics)
    return PartialDynamics([rg => w(f) for (rg, f) in d.parts])
end
function Basics.map_functions(w, d::AbstractDynamics)
    return throw(
        NotImplemented(
            "map_functions has no method for the dynamics form $(typeof(d))";
            required_method="map_functions(w, d::$(nameof(typeof(d))))",
            suggestion="define map_functions(w, d::$(nameof(typeof(d)))), returning d itself if it holds no callback",
            context="map_functions",
        ),
    )
end

"""
$(TYPEDSIGNATURES)

Pieces of the dynamics, as a vector of `rg => f!` pairs, for a state of dimension `n`.
"""
dynamics_parts(d::FullDynamics, n::Integer) = Pair{Rows,Any}[(1:n) => d.f!]
dynamics_parts(d::PartialDynamics, n::Integer) = copy(d).parts

"""
$(TYPEDSIGNATURES)

In-place function on `1:n` assembled from the dynamics. For a partial definition, the
pieces must tile `1:n` (`dynamics_issues` empty); this is not checked again here.
"""
assemble_dynamics(d::FullDynamics, n::Integer) = d.f!
function assemble_dynamics(d::PartialDynamics, n::Integer)
    parts = sort(d.parts; by=first ∘ first)
    # rows copied: the declaration can be read, and changed, by the user
    return Stacked(Tuple(copy.(first.(parts))), Tuple(last.(parts)))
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
            push!(
                issues,
                Issue(
                    "dynamics piece on the empty range $rg";
                    suggestion="remove it",
                    context="dynamics",
                ),
            )
            continue
        end
        if minimum(rg) < 1 || maximum(rg) > n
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
        for i in rg
            covered[i] += 1
        end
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

# Copies of a declared form, so that a model and pre-models share no mutable state: an
# immutable form is itself; a form holding mutable containers adds a method.
Base.copy(d::AbstractDynamics) = d
Base.copy(d::PartialDynamics) = PartialDynamics(d.parts)   # the constructor copies

end # module
