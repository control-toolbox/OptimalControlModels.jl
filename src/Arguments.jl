"""
Arguments of a problem (time, state, control, variable) and the argument layout from
which every callback signature is derived.
"""
module Arguments

using DocStringExtensions: TYPEDEF, TYPEDFIELDS, TYPEDSIGNATURES
using ..Basics
using ..Basics: Basics, name, dimension, components

export AbstractArgument, TimeArgument, StateArgument, ControlArgument, VariableArgument
export default_components,
    check_names, argument_names, parameter_dependence, is_time_dependent

"""
$(TYPEDEF)

Abstract type of the arguments of a problem. A concrete argument has a name, component
names and a dimension (`name`, `components`, `dimension`). New argument kinds (the
parameter λ, later) are new subtypes.
"""
abstract type AbstractArgument end

Basics.name(a::AbstractArgument) = a.name
Basics.components(a::AbstractArgument) = a.components
Basics.dimension(a::AbstractArgument) = length(components(a))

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
Basics.components(a::TimeArgument) = (a.name,)
Basics.dimension(::TimeArgument) = 1

for (T, what) in (
    (:StateArgument, "state ``x``"),
    (:ControlArgument, "control ``u``"),
    (:VariableArgument, "variable ``v``"),
)
    @eval begin
        """
        $(TYPEDEF)

        The $($what): a name and component names, one per dimension. The dimension `N` is
        a type parameter, so that `dimension` is a compile-time constant; the components
        are an immutable tuple. Built from a name and a vector (or tuple) of names.

        $(TYPEDFIELDS)
        """
        struct $T{N} <: AbstractArgument
            "name of the argument"
            name::String
            "names of the components"
            components::NTuple{N,String}
        end
        $T(name::AbstractString, comps::Union{AbstractVector,Tuple}) =
            $T{length(comps)}(String(name), ntuple(i -> String(comps[i]), length(comps)))
        Basics.dimension(::$T{N}) where {N} = N
    end
end

"""
    parameter_dependence(a::AbstractArgument)

Whether the argument is a parameter of the problem (`WithParameter()`) or not
(`NoParameter()`, the default). A model has the trait `WithParameter` when one of its
extension arguments is a parameter.
"""
parameter_dependence(::AbstractArgument) = NoParameter()

"""
    is_time_dependent(a::AbstractArgument)

Whether the argument is a function of time (the state and the control) or a constant
(the variable, and by default an extension argument, such as a parameter). Used by the
display, which writes `x(t)` but `v`.
"""
is_time_dependent(::AbstractArgument) = false

"Whether the values of the argument are complex numbers. Those of the constraints are real."
is_complex(::AbstractArgument) = false

"""
    implicit_names(a, names)

Those of `names` that are names of components of `a` without being in `argument_names(a)`. An
argument with too many components to list them has a method.
"""
implicit_names(::Any, names) = String[]

const _SUBSCRIPTS = ('₀', '₁', '₂', '₃', '₄', '₅', '₆', '₇', '₈', '₉')

_subscript(k::Integer) = join(_SUBSCRIPTS[d + 1] for d in reverse(digits(k)))

"""
$(TYPEDSIGNATURES)

Default component names of an argument named `name` of dimension `n`: `[name]` when
`n == 1`, `[name₁, …, nameₙ]` otherwise.
"""
function default_components(name::AbstractString, n::Integer)
    n ≥ 1 || throw(
        IncorrectArgument(
            "dimension must be at least 1, got $n";
            got="$n",
            expected="an integer at least 1",
            suggestion="give a positive dimension",
            context="default_components",
        ),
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
    return length(c) == 1 && first(c) == name(a) ? [name(a)] : String[name(a); collect(c)]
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

is_time_dependent(::StateArgument) = true
is_time_dependent(::ControlArgument) = true

for T in (:StateArgument, :ControlArgument, :VariableArgument)
    @eval begin
        Base.:(==)(a::$T, b::$T) = a.name == b.name && a.components == b.components
        Base.hash(a::$T, h::UInt) =
            hash(a.components, hash(a.name, hash($(QuoteNode(T)), h)))
    end
end

end # module
