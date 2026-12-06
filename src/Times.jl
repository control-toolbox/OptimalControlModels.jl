"""
Time points of a problem: the initial and final times, fixed or free, in a registry of
named time points, open to interior times later.
"""
module Times

using DocStringExtensions
using ..Basics
import ..Basics: name

export AbstractTimePoint, FixedTime, FreeTime, TimeRegistry
export time_value, is_fixed, is_free, time_index, initial_point, final_point,
    interior_points

"""
$(TYPEDEF)

Abstract type of a named time point. Concrete points are `FixedTime` (a value) and
`FreeTime` (an index into the variable ``v``).
"""
abstract type AbstractTimePoint end

name(p::AbstractTimePoint) = p.name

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
    throw(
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
            context="time_value",
        ),
    )
    return v[p.index]
end
function time_value(p::FreeTime, ::Nothing)
    throw(
        PreconditionError(
            "time \"$(p.name)\" is free, its value needs the variable";
            suggestion="pass the value of the variable",
            context="time_value",
        ),
    )
end
function _bad_index(p::FreeTime)
    throw(
        IncorrectArgument(
            "scalar variable given for time \"$(p.name)\" of index $(p.index)";
            context="time_value",
        ),
    )
end

"""
$(TYPEDEF)

Registry of the named time points of a problem: the initial and final times first, then
interior time points (not in v0.1), in order. The initial and final points are type
parameters, so that their getters are type-stable.

$(TYPEDFIELDS)
"""
struct TimeRegistry{P0<:AbstractTimePoint,PF<:AbstractTimePoint}
    "initial time"
    initial::P0
    "final time"
    final::PF
    "interior time points, by name"
    interior::Vector{AbstractTimePoint}
end
TimeRegistry(p0, pf) = TimeRegistry(p0, pf, AbstractTimePoint[])

"Initial time point."
initial_point(r::TimeRegistry) = r.initial
"Final time point."
final_point(r::TimeRegistry) = r.final
"Interior time points."
interior_points(r::TimeRegistry) = r.interior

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
