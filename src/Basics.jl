"""
Exceptions, traits and their predicates (those of CTBase, and a few more), and the generic functions that other
submodules extend.
"""
module Basics

using CTBase: Exceptions, Traits
using .Exceptions:
    CTException, IncorrectArgument, PreconditionError, NotImplemented, ParsingError, Issue
using .Traits:
    TimeDependence,
    Autonomous,
    NonAutonomous,
    ControlDependence,
    WithControl,
    ControlFree,
    VariableDependence,
    WithVariable,
    NoVariable
using .Traits: time_dependence, control_dependence, variable_dependence
using .Traits: is_autonomous, is_nonautonomous, has_control, is_control_free, has_variable
using DocStringExtensions: TYPEDEF, TYPEDFIELDS, TYPEDSIGNATURES
using Compat: @compat

# The exceptions and the traits of the time, the control and the variable are those of CTBase:
# one owner for each name. OCM adds its methods to them, and exports them again.
export CTException,
    IncorrectArgument,
    PreconditionError,
    NotImplemented,
    InconsistentModel,
    InconsistentSolution,
    ParsingError,
    Issue
export TimeDependence, Autonomous, NonAutonomous
export ControlDependence, WithControl, ControlFree
export VariableDependence, WithVariable, NoVariable
export ParameterDependence, WithParameter, NoParameter
export time_dependence, control_dependence, variable_dependence
export is_autonomous,
    is_nonautonomous, has_control, is_control_free, has_variable, has_parameter
export name, dimension, components

# ---------------------------------------------------------------------------------------
# Exceptions
# ---------------------------------------------------------------------------------------

function _count_text(issues)
    return length(issues) == 1 ? "1 inconsistency" : "$(length(issues)) inconsistencies"
end

"""
$(TYPEDEF)

`build` found the pre-model inconsistent; `issues` holds every problem found.

$(TYPEDFIELDS)
"""
struct InconsistentModel <: CTException
    "summary of what is wrong"
    msg::String
    "how to fix it, or `nothing`"
    suggestion::Union{String,Nothing}
    "where it was detected, or `nothing`"
    context::Union{String,Nothing}
    "every problem found"
    issues::Vector{Issue}
end
function InconsistentModel(issues::Vector{Issue}; context="build")
    return InconsistentModel(
        "$(_count_text(issues)) found", "fix every issue listed below", context, issues
    )
end

"""
$(TYPEDEF)

`Solution` found its arguments inconsistent with the model; `issues` holds every problem
found.

$(TYPEDFIELDS)
"""
struct InconsistentSolution <: CTException
    "summary of what is wrong"
    msg::String
    "how to fix it, or `nothing`"
    suggestion::Union{String,Nothing}
    "where it was detected, or `nothing`"
    context::Union{String,Nothing}
    "every problem found"
    issues::Vector{Issue}
end
function InconsistentSolution(issues::Vector{Issue}; context="Solution")
    return InconsistentSolution(
        "$(_count_text(issues)) found", "fix every issue listed below", context, issues
    )
end

# The statements of a block (`@def`, `@update`, `@update!`) that are not understood, each with
# its statement, its file and its line. The suggestions are those of the issues.
function parsing_error(issues::Vector{Issue})
    k = length(issues)
    msg = k == 1 ? "1 statement is not understood" : "$k statements are not understood"
    return ParsingError(msg; issues)
end

# The same exception with another suggestion or context, every other field kept: for an
# error rethrown where more is known of where it happened.
function amend(e::IncorrectArgument; suggestion=e.suggestion, context=e.context)
    return IncorrectArgument(e.msg; e.got, e.expected, suggestion, context)
end
function amend(e::PreconditionError; suggestion=e.suggestion, context=e.context)
    return PreconditionError(e.msg; e.reason, suggestion, context)
end
function amend(e::NotImplemented; suggestion=e.suggestion, context=e.context)
    return NotImplemented(e.msg; e.required_method, suggestion, context)
end

# An error as a part of a message: the exceptions of CTBase are displayed in a frame of several
# lines, which has no place there.
function error_text(@nospecialize(e))
    text = _known_error_text(e)
    text === nothing || return text
    e isa CTException || return sprint(showerror, e)
    said = String[e.msg]
    for f in (:suggestion, :context)
        x = hasfield(typeof(e), f) ? getfield(e, f) : nothing
        isnothing(x) || push!(said, "$f: $x")
    end
    return string(nameof(typeof(e)), ": ", join(said, "; "))
end

# The same when the type of the exception is not known to the compiler, for the paths that a
# compiled program (`juliac --trim=safe`) takes: there, `showerror` of any exception is
# refused. The text of an exception that is not of CTBase nor of the package is the name of its
# type and what is wrong, for the usual ones; the name alone for the others.
function static_error_text(@nospecialize(e))
    text = _known_error_text(e)
    text === nothing || return text
    m = _what_is_wrong(e)
    e isa ErrorException && !isempty(m) && return m
    name = _type_name(e)
    return isempty(m) ? name : name * ": " * m
end

# The name of the type of an object that is not known to the compiler. The type goes through a
# vector: inferred as `Type{<:Exception}`, and not `DataType`, it makes `nameof` a dynamic call.
_type_name(@nospecialize(e)) = String(nameof(Any[typeof(e)][1]::DataType)::Symbol)

function _what_is_wrong(@nospecialize(e))
    if e isa UndefVarError
        return "`" * String(e.var) * "` not defined"
    elseif e isa MethodError
        f = String(nameof(typeof(e.f)::DataType)::Symbol)
        return "no method matching " * String(lstrip(f, '#')) * " for these arguments"
    elseif e isa BoundsError
        return isdefined(e, :i) ? "no element at index " * _piece(e.i) : ""
    elseif e isa KeyError
        return "key " * _piece(e.key) * " not found"
    elseif e isa InexactError
        return "in " * String(e.func)
    end
    return isdefined(e, :msg) ? _message(getfield(e, :msg)) : ""
end

# the text of an exception of CTBase or of the package, nothing for another one: the type is
# found by a chain of `isa`, so that every call is static
function _known_error_text(@nospecialize(e))
    if e isa InconsistentModel
        return sprint(showerror, e)
    elseif e isa InconsistentSolution
        return sprint(showerror, e)
    elseif e isa IncorrectArgument
        t = _and("IncorrectArgument: " * e.msg, "got", e.got)
        t = _and(t, "expected", e.expected)
        return _and(_and(t, "suggestion", e.suggestion), "context", e.context)
    elseif e isa PreconditionError
        t = _and("PreconditionError: " * e.msg, "reason", e.reason)
        return _and(_and(t, "suggestion", e.suggestion), "context", e.context)
    elseif e isa NotImplemented
        t = _and("NotImplemented: " * e.msg, "required method", e.required_method)
        return _and(_and(t, "suggestion", e.suggestion), "context", e.context)
    elseif e isa ParsingError
        t = "ParsingError: " * e.msg
        t = _and(_and(t, "suggestion", e.suggestion), "context", e.context)
        for i in e.issues
            t *= "; " * i.msg
        end
        return t
    end
    return nothing
end
_and(text::String, field::String, ::Nothing) = text
_and(text::String, field::String, x::String) = text * "; " * field * ": " * x

# The text of a message. Base writes some of them (`sqrt(-1.0)`, the sizes of a product) only
# when they are read, from pieces whose types are not known.
function _message(@nospecialize(m))
    m isa String && return m
    m isa SubString{String} && return String(m)
    m isa LazyString || return ""
    parts, out = m.parts, ""
    for i in 1:nfields(parts)
        out *= _piece(getfield(parts, i))
    end
    return out
end

# a piece of a message, of one of the usual types, "…" for another one
function _piece(@nospecialize(p))
    p isa String && return p
    p isa SubString{String} && return String(p)
    p isa LazyString && return _message(p)
    p isa Symbol && return String(p)
    p isa Int && return string(p)
    p isa Float64 && return string(p)
    p isa Float32 && return string(p)
    p isa DataType && return String(nameof(p)::Symbol)
    p isa UnitRange{Int} && return string(first(p), ":", last(p))
    p isa Base.OneTo{Int} && return string("1:", last(p))
    if p isa Tuple
        nfields(p) == 1 && return "(" * _piece(getfield(p, 1)) * ",)"
        out = ""
        for i in 1:nfields(p)
            out *= (i == 1 ? "" : ", ") * _piece(getfield(p, i))
        end
        return "(" * out * ")"
    end
    return "…"
end

function Base.showerror(io::IO, e::Union{InconsistentModel,InconsistentSolution})
    print(io, nameof(typeof(e)), ": ", e.msg)
    for (k, i) in enumerate(e.issues)
        print(io, "\n  ", k, ". ", i.msg)
        isnothing(i.suggestion) || print(io, " (", i.suggestion, ")")
        isnothing(i.context) || print(io, " [", i.context, "]")
    end
    isnothing(e.context) || print(io, "\n  context: ", e.context)
    return nothing
end

# ---------------------------------------------------------------------------------------
# Traits
# ---------------------------------------------------------------------------------------

"Parameter dependence of a problem: `WithParameter` or `NoParameter`."
abstract type ParameterDependence end
"The problem has a parameter (an extension argument; none in v0.1)."
struct WithParameter <: ParameterDependence end
"The problem has no parameter."
struct NoParameter <: ParameterDependence end

"""
$(TYPEDSIGNATURES)

Whether the problem has a parameter: an extension argument whose
`parameter_dependence` is `WithParameter` (none of the arguments of v0.1 is one).
"""
has_parameter(::WithParameter) = true
has_parameter(::NoParameter) = false

# ---------------------------------------------------------------------------------------
# Generic functions owned by OCM, extended by the other submodules
# ---------------------------------------------------------------------------------------

"""
    name(a)

Name of `a` (an argument, a time point), as a `String`.
"""
function name end

"""
    dimension(a)

Dimension of `a` (an argument, a constraint block).
"""
function dimension end

"""
    value_size(a)

The size of a value of `a`, an argument or a trajectory: `()` for a number, `(n,)` for a
vector, `(n, k)` for a matrix. By default, a number in dimension 1 and a vector otherwise.

**Domain interface** (hook): a domain whose state has another shape adds a method for the
type of its state. Its callbacks then receive values of this size when they are called with
the values of a solution (`computed_violation`, `TestKit.check_solution`).
"""
value_size(a) = (n=dimension(a); n == 1 ? () : (n,))

"""
    components(a)

Component names of the argument `a`: a tuple of strings for the arguments of the
package (immutable), any collection of strings for an extension argument.
"""
function components end

"""
    map_functions(w, x)

`x` with each of its callbacks `f` replaced by `w(f)`, everything else unchanged: a new
object that shares no mutable state with `x`. The package's dynamics forms, objective
terms and constraint declarations have methods (a box declaration, which holds no
callback, is copied). A transformation of all the callbacks of a problem, such as
closing them over a fixed parameter, is written with it without listing these families:
`map_functions!(w, pre)` on a pre-model, `map_functions(w, ocp)` on a built model.

An extension that defines a dynamics form, an objective term or a constraint
declaration holding callbacks adds its method; the fallbacks of the abstract types throw
a `NotImplemented`, so that no callback is left untouched silently.
"""
function map_functions end

# What a callback says of itself. A function given by hand says nothing; those made from the
# statements of the abstract syntax add methods, so that what is known of them stays with
# them through every edit.

"Whether the callback `f` depends explicitly on the time, or `nothing` when it is not known."
reads_time(@nospecialize(f)) = nothing

"""
    obsolete_reason(f, dims; rows)

Why the callback `f` no longer fits arguments of dimensions `dims = (state, control,
variable)` (0 for an absent one), as a string, or `nothing`. With `rows=true`, `f` writes one
row per component of the state.
"""
obsolete_reason(@nospecialize(f), dims; rows::Bool=false) = nothing

"""
    unfit_reason(f, state)

Why the function `f` of a statement holds a value that does not fit the state any more, or
`nothing`.
"""
unfit_reason(@nospecialize(f), @nospecialize(state)) = nothing

# The same two questions for a function whose type is known to the compiler, which then knows
# the type of the answer (`map_functions` on a model). The functions of the statements add
# methods.
typed_reads_time(f::F) where {F} = reads_time(f)
function typed_misfit(f::F, dims, state, rows::Bool) where {F}
    reason = obsolete_reason(f, dims; rows)
    return reason === nothing ? unfit_reason(f, state) : reason
end

"""
    map_callback(w, f)

The callback `f` of a cost or of a constraint, transformed by `w`. An object that is data of the
problem, and not a function of the user, has a method that returns it unchanged.
"""
map_callback(w, f) = w(f)

end # module
