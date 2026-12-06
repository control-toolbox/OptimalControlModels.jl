"""
Arguments of a problem (time, state, control, variable) and the argument layout from
which every callback signature is derived.
"""
module Arguments

using DocStringExtensions
using ..Basics
import ..Basics: name, dimension, components

export AbstractArgument, TimeArgument, StateArgument, ControlArgument, VariableArgument
export ArgumentLayout, path_slots, endpoint_slots
export default_components, check_names, argument_names

"""
$(TYPEDEF)

Abstract type of the arguments of a problem. A concrete argument has a name, component
names and a dimension (`name`, `components`, `dimension`). New argument kinds (the
parameter λ, later) are new subtypes.
"""
abstract type AbstractArgument end

name(a::AbstractArgument) = a.name
components(a::AbstractArgument) = a.components
dimension(a::AbstractArgument) = length(components(a))

# The time is an argument of dimension 1 whose only component is itself.
"""
$(TYPEDEF)

The time ``t``, of dimension 1.

$(TYPEDFIELDS)
"""
struct TimeArgument <: AbstractArgument
    "name of the time"
    name::String
end
components(a::TimeArgument) = [a.name]
dimension(::TimeArgument) = 1

for (T, what) in (
    (:StateArgument, "state ``x``"),
    (:ControlArgument, "control ``u``"),
    (:VariableArgument, "variable ``v``"),
)
    @eval begin
        """
        $(TYPEDEF)

        The $($what): a name and component names, one per dimension.

        $(TYPEDFIELDS)
        """
        struct $T <: AbstractArgument
            "name of the argument"
            name::String
            "names of the components"
            components::Vector{String}
        end
    end
end

const _SUBSCRIPTS = ('₀', '₁', '₂', '₃', '₄', '₅', '₆', '₇', '₈', '₉')

_subscript(k::Integer) = join(_SUBSCRIPTS[d + 1] for d in reverse(digits(k)))

"""
$(TYPEDSIGNATURES)

Default component names of an argument named `name` of dimension `n`: `[name]` when
`n == 1`, `[name₁, …, nameₙ]` otherwise.
"""
function default_components(name::AbstractString, n::Integer)
    n ≥ 1 || throw(
        IncorrectArgument("dimension must be at least 1, got $n"; context="default_components")
    )
    n == 1 && return [String(name)]
    return [string(name, _subscript(k)) for k in 1:n]
end

"""
$(TYPEDSIGNATURES)

Names that an argument adds to the namespace of the problem: its name and its component
names, without repeating the name of a dimension-1 argument whose single component bears
it.
"""
function argument_names(a::AbstractArgument)
    c = components(a)
    return length(c) == 1 && c[1] == name(a) ? [name(a)] : [name(a); c]
end

"""
$(TYPEDSIGNATURES)

Issues for every name that appears more than once in `names`, a vector of
`name => origin` pairs (the origin says which declaration brought the name).
"""
function check_names(names::AbstractVector)
    issues = Issue[]
    seen = Dict{String,String}()
    for (nm, origin) in names
        nm, origin = String(nm), String(origin)
        if haskey(seen, nm)
            push!(
                issues,
                Issue(
                    "name \"$nm\" is used twice ($(seen[nm]) and $origin)";
                    suggestion="give distinct names to the time, the arguments and their components",
                    context="names",
                ),
            )
        else
            seen[nm] = origin
        end
    end
    return issues
end

"""
$(TYPEDEF)

Ordered list of the arguments passed to callbacks. The base slots `(t, x, u, v)` (path
shape) and `(x0, xf, v)` (endpoint shape) are always present; extension arguments (the
parameter λ, later) follow, only when declared.

$(TYPEDFIELDS)
"""
struct ArgumentLayout
    "symbols of the extension slots, in order, after `v`"
    extensions::Vector{Symbol}
end
ArgumentLayout() = ArgumentLayout(Symbol[])

"""
$(TYPEDSIGNATURES)

Slots of a path-shape callback, `(:t, :x, :u, :v)` followed by the extension slots.
"""
path_slots(l::ArgumentLayout) = (:t, :x, :u, :v, l.extensions...)

"""
$(TYPEDSIGNATURES)

Slots of an endpoint-shape callback, `(:x0, :xf, :v)` followed by the extension slots.
"""
endpoint_slots(l::ArgumentLayout) = (:x0, :xf, :v, l.extensions...)

Base.:(==)(a::ArgumentLayout, b::ArgumentLayout) = a.extensions == b.extensions
Base.hash(a::ArgumentLayout, h::UInt) = hash(a.extensions, hash(:ArgumentLayout, h))

for T in (:StateArgument, :ControlArgument, :VariableArgument)
    @eval begin
        Base.:(==)(a::$T, b::$T) = a.name == b.name && a.components == b.components
        Base.hash(a::$T, h::UInt) = hash(a.components, hash(a.name, hash($(QuoteNode(T)), h)))
    end
end

end # module
