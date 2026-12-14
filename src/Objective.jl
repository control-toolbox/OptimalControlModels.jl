"""
Objective: a criterion and a set of terms (Mayer, Lagrange; new terms later).
"""
module Objective

using DocStringExtensions: TYPEDEF, TYPEDFIELDS, TYPEDSIGNATURES
using ..Basics
using ..Basics: map_callback

export AbstractObjectiveTerm, MayerTerm, LagrangeTerm, ObjectiveFunction
export criterion, terms, find_term, has_term
using ..Basics: Basics, map_functions

"""
$(TYPEDEF)

Abstract type of the terms of a cost. New terms (a cost at an interior time, for
example) are new subtypes; each implements `map_functions` (the term itself when it holds
no callback).
"""
abstract type AbstractObjectiveTerm end

"""
$(TYPEDEF)

Mayer term ``g(x_0, x_f, v)``, endpoint shape, scalar value.

$(TYPEDFIELDS)
"""
struct MayerTerm{F} <: AbstractObjectiveTerm
    "function `g(x0, xf, v)`"
    g::F
end

"""
$(TYPEDEF)

Lagrange term ``\\int f^0(t, x, u, v)\\,\\mathrm{d}t``, path shape, scalar value.

$(TYPEDFIELDS)
"""
struct LagrangeTerm{F} <: AbstractObjectiveTerm
    "integrand `f0(t, x, u, v)`"
    f0::F
end

"""
    cost_term(::Val{keyword}, f)

The term of the cost that a keyword of `objective!` other than `mayer` and `lagrange` declares.
An extension adds a method for its keyword, and one of `is_cost`.
"""
function cost_term end

"Whether `objective!` takes the keyword `k`, given as `Val(k)`, besides `mayer` and `lagrange`."
is_cost(@nospecialize(k::Val)) = false

"""
    term_issues(term, state)

Inconsistencies between a term of the cost and the state, a vector of `Issue`.
"""
term_issues(@nospecialize(term), @nospecialize(state)) = Issue[]

"""
$(TYPEDEF)

Objective of a problem: the criterion (`:min` or `:max`) and the terms of the cost, a
tuple so that finding a term is type-stable.

$(TYPEDFIELDS)
"""
struct ObjectiveFunction{T<:Tuple}
    "`:min` or `:max`"
    criterion::Symbol
    "terms of the cost"
    terms::T
end

# the type of `w` is a parameter, so that the calls are specialised on it
Basics.map_functions(w::W, t::MayerTerm) where {W} = MayerTerm(map_callback(w, t.g))
Basics.map_functions(w::W, t::LagrangeTerm) where {W} = LagrangeTerm(map_callback(w, t.f0))
function Basics.map_functions(w, t::AbstractObjectiveTerm)
    return throw(
        NotImplemented(
            "map_functions has no method for the objective term $(typeof(t))";
            required_method="map_functions(w, t::$(nameof(typeof(t))))",
            suggestion="define map_functions(w, t::$(nameof(typeof(t)))), returning t itself if it holds no callback",
            context="map_functions",
        ),
    )
end
function Basics.map_functions(w::W, o::ObjectiveFunction) where {W}
    return ObjectiveFunction(o.criterion, map(t -> map_functions(w, t), o.terms))
end

"Criterion of the objective, `:min` or `:max`."
criterion(o::ObjectiveFunction) = o.criterion
"Terms of the objective."
terms(o::ObjectiveFunction) = o.terms

@inline _find(::Type, ::Tuple{}) = nothing
@inline _find(::Type{T}, t::Tuple) where {T} =
    first(t) isa T ? first(t) : _find(T, Base.tail(t))

"""
$(TYPEDSIGNATURES)

The first term of type `T` of the objective, or `nothing`.
"""
function find_term(o::ObjectiveFunction, ::Type{T}) where {T<:AbstractObjectiveTerm}
    return _find(T, o.terms)
end

"""
$(TYPEDSIGNATURES)

Whether the objective has a term of type `T`.
"""
function has_term(o::ObjectiveFunction, ::Type{T}) where {T<:AbstractObjectiveTerm}
    return !isnothing(find_term(o, T))
end

# functions by identity, objects with an equality of their own by value
Base.:(==)(a::MayerTerm, b::MayerTerm) = a.g === b.g || isequal(a.g, b.g)
Base.:(==)(a::LagrangeTerm, b::LagrangeTerm) = a.f0 === b.f0 || isequal(a.f0, b.f0)
function Base.:(==)(a::ObjectiveFunction, b::ObjectiveFunction)
    return a.criterion == b.criterion && a.terms == b.terms
end
Base.hash(t::MayerTerm, h::UInt) = hash(t.g, hash(:MayerTerm, h))
Base.hash(t::LagrangeTerm, h::UInt) = hash(t.f0, hash(:LagrangeTerm, h))
function Base.hash(o::ObjectiveFunction, h::UInt)
    return hash(o.terms, hash(o.criterion, hash(:ObjectiveFunction, h)))
end

end # module
