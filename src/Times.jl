"""
Time points of a problem: the initial and final times, fixed or free, and interior time
points, in an immutable registry of named time points.
"""
module Times

using DocStringExtensions: TYPEDEF, TYPEDFIELDS, TYPEDSIGNATURES
using ..Basics
using ..Basics: Basics, name

export AbstractTimePoint, FixedTime, FreeTime, TimeRegistry
export time_value,
    is_fixed, is_free, time_index, initial_point, final_point, interior_points, find_point

"""
$(TYPEDEF)

Abstract type of a named time point. Concrete points are `FixedTime` (a value) and
`FreeTime` (an index into the variable ``v``).
"""
abstract type AbstractTimePoint end

Basics.name(p::AbstractTimePoint) = p.name

"""
$(TYPEDEF)

A time point with a fixed value.

$(TYPEDFIELDS)
"""
struct FixedTime{T<:Real} <: AbstractTimePoint
    "name of the time point"
    name::String
    "value"
    value::T
end

"""
$(TYPEDEF)

A free time point: the component `index` of the variable ``v``.

$(TYPEDFIELDS)
"""
struct FreeTime <: AbstractTimePoint
    "name of the time point"
    name::String
    "index of the time in the variable"
    index::Int
end

"Whether the time point is fixed."
is_fixed(::FixedTime) = true
is_fixed(::FreeTime) = false
"Whether the time point is free."
is_free(p::AbstractTimePoint) = !is_fixed(p)

"""
$(TYPEDSIGNATURES)

Index in ``v`` of a free time point.
"""
time_index(p::FreeTime) = p.index
function time_index(p::FixedTime)
    return throw(
        PreconditionError(
            "time \"$(p.name)\" is fixed, it has no index in the variable";
            suggestion="check the time with has_free_initial_time or has_free_final_time first",
            context="time_index",
        ),
    )
end

"""
$(TYPEDSIGNATURES)

Value of the time point for the variable value `v` (a scalar when ``q = 1``, a vector
otherwise; ignored for a fixed time).
"""
time_value(p::FixedTime, v) = p.value
time_value(p::FreeTime, v::Real) = (p.index == 1 ? v : _bad_index(p))
function time_value(p::FreeTime, v::AbstractVector)
    checkbounds(Bool, v, p.index) || throw(
        IncorrectArgument(
            "variable of length $(length(v)) given for time \"$(p.name)\" of index $(p.index)";
            got="a variable of length $(length(v))",
            expected="a variable of length at least $(p.index)",
            suggestion="pass the whole variable",
            context="time_value",
        ),
    )
    return v[p.index]
end
function time_value(p::FreeTime, ::Nothing)
    return throw(
        PreconditionError(
            "time \"$(p.name)\" is free, its value needs the variable";
            suggestion="pass the value of the variable",
            context="time_value",
        ),
    )
end
function _bad_index(p::FreeTime)
    return throw(
        IncorrectArgument(
            "scalar variable given for time \"$(p.name)\" of index $(p.index)";
            got="a scalar variable",
            expected="a vector of length at least $(p.index)",
            suggestion="pass the whole variable, as a vector",
            context="time_value",
        ),
    )
end

"""
$(TYPEDEF)

Registry of the named time points of a problem: the initial and final times first, then
interior time points, in order of declaration. The initial and final points are type
parameters, so that their getters are type-stable.

$(TYPEDFIELDS)
"""
struct TimeRegistry{P0<:AbstractTimePoint,PF<:AbstractTimePoint,I<:NamedTuple}
    "initial time"
    initial::P0
    "final time"
    final::PF
    "interior time points, a `NamedTuple` keyed by name, in order of declaration"
    interior::I
    function TimeRegistry(
        p0::P0, pf::PF, interior::I
    ) where {P0<:AbstractTimePoint,PF<:AbstractTimePoint,I<:NamedTuple}
        (name(p0) == "t0" && name(pf) == "tf") || throw(
            IncorrectArgument(
                "the initial and final time points are named \"t0\" and \"tf\"";
                suggestion="name the initial and final time points \"t0\" and \"tf\"",
                context="TimeRegistry",
            ),
        )
        for (k, p) in pairs(interior)
            p isa AbstractTimePoint || throw(
                IncorrectArgument(
                    "interior point :$k is not a time point";
                    suggestion="give time points as interior points",
                    context="TimeRegistry",
                ),
            )
            Symbol(name(p)) === k || throw(
                IncorrectArgument(
                    "interior point :$k is named \"$(name(p))\"";
                    suggestion="name the interior point after its key",
                    context="TimeRegistry",
                ),
            )
        end
        return new{P0,PF,I}(p0, pf, interior)
    end
end
TimeRegistry(p0, pf) = TimeRegistry(p0, pf, NamedTuple())

"Initial time point."
initial_point(r::TimeRegistry) = r.initial
"Final time point."
final_point(r::TimeRegistry) = r.final
"Interior time points, a tuple in order of declaration."
interior_points(r::TimeRegistry) = values(r.interior)

"""
$(TYPEDSIGNATURES)

The time point named `s` (`:t0`, `:tf`, or an interior point), or `nothing`. With a
constant symbol, the result is inferred (the points are type parameters).
"""
@inline function find_point(r::TimeRegistry, s::Symbol)
    s === :t0 && return r.initial      # the names of the initial and final points are
    s === :tf && return r.final        # fixed (time! reserves them)
    return haskey(r.interior, s) ? getfield(r.interior, s) : nothing
end

"""
    on_point(f, times, name)

`f(p)` for the time point `p` of the registry named `name`, a `Symbol`; an `IncorrectArgument`
when there is none. The calls are unrolled: the compiler knows the type of `p` in each one, even
when the name is known at run time only.

**Domain interface** (helper).
"""
@generated function on_point(f::F, r::TimeRegistry{P0,PF,I}, s::Symbol) where {F,P0,PF,I}
    calls = [
        :(s === $(QuoteNode(k)) && return f(getfield(r.interior, $(QuoteNode(k))))) for
        k in fieldnames(I)
    ]
    return quote
        s === :t0 && return f(r.initial)
        s === :tf && return f(r.final)
        $(calls...)
        return _no_point(s)
    end
end
@noinline function _no_point(s::Symbol)
    return throw(
        IncorrectArgument(
            "no time point named $s"; suggestion="declare it with time_point!"
        ),
    )
end

# other names for the interior points that are keys of `names`
function renamed_points(r::TimeRegistry, names)
    points = map(values(r.interior)) do p
        nm = get(names, p.name, p.name)
        return p isa FixedTime ? FixedTime(nm, p.value) : FreeTime(nm, p.index)
    end
    keys = Tuple(Symbol(p.name) for p in points)
    return TimeRegistry(r.initial, r.final, NamedTuple{keys}(points))
end

# the interior points called `names` first, in this order, then the others
function _ordered(r::TimeRegistry, names)
    ks = collect(keys(r.interior))
    first_ones = filter(in(ks), collect(Symbol, names))
    order = union(first_ones, ks)
    order == ks && return r
    interior = NamedTuple{Tuple(order)}(Tuple(r.interior[k] for k in order))
    return TimeRegistry(r.initial, r.final, interior)
end

# A registry with the interior point `p` added, or replacing the point of the same name
# at its position.
function _with_point(r::TimeRegistry, p::AbstractTimePoint)
    return TimeRegistry(
        r.initial, r.final, merge(r.interior, NamedTuple{(Symbol(name(p)),)}((p,)))
    )
end
# A registry without the interior point `s`.
function _without_point(r::TimeRegistry, s::Symbol)
    return TimeRegistry(r.initial, r.final, Base.structdiff(r.interior, NamedTuple{(s,)}))
end

Base.:(==)(a::FixedTime, b::FixedTime) = a.name == b.name && isequal(a.value, b.value)
Base.:(==)(a::FreeTime, b::FreeTime) = a.name == b.name && a.index == b.index
function Base.:(==)(a::TimeRegistry, b::TimeRegistry)
    return a.initial == b.initial && a.final == b.final && a.interior == b.interior
end
Base.hash(p::FixedTime, h::UInt) = hash(p.value, hash(p.name, hash(:FixedTime, h)))
Base.hash(p::FreeTime, h::UInt) = hash(p.index, hash(p.name, hash(:FreeTime, h)))
function Base.hash(r::TimeRegistry, h::UInt)
    return hash(r.interior, hash(r.final, hash(r.initial, hash(:TimeRegistry, h))))
end

end # module
