"""
Aliases, exceptions, traits and their predicates, and the generic functions that other
submodules extend.
"""
module Basics

using DocStringExtensions: TYPEDEF, TYPEDFIELDS, TYPEDSIGNATURES
using Compat: @compat

export OCMException,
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
export is_autonomous,
    is_nonautonomous, has_control, is_control_free, has_variable, has_parameter
export name, dimension, components

# ---------------------------------------------------------------------------------------
# Exceptions
# ---------------------------------------------------------------------------------------

"""
$(TYPEDEF)

Abstract type of the exceptions thrown by OptimalControlModels. Every subtype has the
fields `reason` (what is wrong), `suggestion` (how to fix it) and `context` (where it
was detected).
"""
abstract type OCMException <: Exception end

"""
$(TYPEDEF)

A setter or a getter received an invalid value. `got` and `expected`, when set, say
what was received and what was expected.

$(TYPEDFIELDS)
"""
struct IncorrectArgument <: OCMException
    "what is wrong"
    reason::String
    "what was received (empty if not given)"
    got::String
    "what was expected (empty if not given)"
    expected::String
    "how to fix it"
    suggestion::String
    "where it was detected"
    context::String
end
function IncorrectArgument(
    reason::AbstractString; got="", expected="", suggestion="", context=""
)
    return IncorrectArgument(
        string(reason), string(got), string(expected), string(suggestion), string(context)
    )
end

"""
$(TYPEDEF)

A call came at the wrong moment: a second call of a setter without `replace=true`, a
requirement not declared, an unknown label, and so on.

$(TYPEDFIELDS)
"""
struct PreconditionError <: OCMException
    "what is wrong"
    reason::String
    "how to fix it"
    suggestion::String
    "where it was detected"
    context::String
end
function PreconditionError(reason::AbstractString; suggestion="", context="")
    return PreconditionError(string(reason), string(suggestion), string(context))
end

"""
$(TYPEDEF)

A method that an extension type must define is missing: a fallback of an extension
interface (a dynamics form, an objective term, a constraint kind or declaration) was
reached. `required_method` names the method to add.

$(TYPEDFIELDS)
"""
struct NotImplemented <: OCMException
    "what is wrong"
    reason::String
    "the method to define"
    required_method::String
    "how to fix it"
    suggestion::String
    "where it was detected"
    context::String
end
function NotImplemented(
    reason::AbstractString; required_method="", suggestion="", context=""
)
    return NotImplemented(
        string(reason), string(required_method), string(suggestion), string(context)
    )
end

"""
$(TYPEDEF)

One problem found by `build` or `validate`.

$(TYPEDFIELDS)
"""
struct Issue
    "what is wrong"
    reason::String
    "how to fix it"
    suggestion::String
    "where it was detected"
    context::String
end
function Issue(reason::AbstractString; suggestion="", context="")
    return Issue(string(reason), string(suggestion), string(context))
end

"""
$(TYPEDEF)

`build` found the pre-model inconsistent; `issues` holds every problem found.

$(TYPEDFIELDS)
"""
struct InconsistentModel <: OCMException
    "summary of what is wrong"
    reason::String
    "how to fix it"
    suggestion::String
    "where it was detected"
    context::String
    "every problem found"
    issues::Vector{Issue}
end
function InconsistentModel(issues::Vector{Issue}; context="build")
    k = length(issues)
    reason = k == 1 ? "1 inconsistency found" : "$k inconsistencies found"
    return InconsistentModel(
        reason, "fix every issue listed below", string(context), issues
    )
end

"""
$(TYPEDEF)

`Solution` found its arguments inconsistent with the model; `issues` holds every problem
found.

$(TYPEDFIELDS)
"""
struct InconsistentSolution <: OCMException
    "summary of what is wrong"
    reason::String
    "how to fix it"
    suggestion::String
    "where it was detected"
    context::String
    "every problem found"
    issues::Vector{Issue}
end
function InconsistentSolution(issues::Vector{Issue}; context="Solution")
    k = length(issues)
    reason = k == 1 ? "1 inconsistency found" : "$k inconsistencies found"
    return InconsistentSolution(
        reason, "fix every issue listed below", string(context), issues
    )
end

"""
$(TYPEDEF)

Statements of a block (`@def`, `@update`, `@update!`) are not understood; `issues` holds
every problem found, each with its statement, its file and its line.

$(TYPEDFIELDS)
"""
struct ParsingError <: OCMException
    "summary of what is wrong"
    reason::String
    "how to fix it"
    suggestion::String
    "where it was detected"
    context::String
    "every problem found"
    issues::Vector{Issue}
end
function ParsingError(issues::Vector{Issue}; context="")
    k = length(issues)
    reason = k == 1 ? "1 statement is not understood" : "$k statements are not understood"
    suggestion = k == 1 ? only(issues).suggestion : "fix every issue listed below"
    return ParsingError(reason, suggestion, string(context), issues)
end

function _show_fields(io::IO, e)
    isempty(e.suggestion) || print(io, "\n  suggestion: ", e.suggestion)
    isempty(e.context) || print(io, "\n  context: ", e.context)
    return nothing
end

function Base.showerror(io::IO, e::PreconditionError)
    print(io, nameof(typeof(e)), ": ", e.reason)
    return _show_fields(io, e)
end

function Base.showerror(io::IO, e::IncorrectArgument)
    print(io, nameof(typeof(e)), ": ", e.reason)
    isempty(e.got) || print(io, "\n  got: ", e.got)
    isempty(e.expected) || print(io, "\n  expected: ", e.expected)
    return _show_fields(io, e)
end

function Base.showerror(io::IO, e::NotImplemented)
    print(io, nameof(typeof(e)), ": ", e.reason)
    isempty(e.required_method) || print(io, "\n  required method: ", e.required_method)
    return _show_fields(io, e)
end

# The same exception with another suggestion or context, every other field kept: for an
# error rethrown where more is known of where it happened.
function amend(e::IncorrectArgument; suggestion=e.suggestion, context=e.context)
    return IncorrectArgument(e.reason; e.got, e.expected, suggestion, context)
end
function amend(e::PreconditionError; suggestion=e.suggestion, context=e.context)
    return PreconditionError(e.reason; suggestion, context)
end
function amend(e::NotImplemented; suggestion=e.suggestion, context=e.context)
    return NotImplemented(e.reason; e.required_method, suggestion, context)
end

function Base.show(io::IO, ::MIME"text/plain", i::Issue)
    print(io, i.reason)
    isempty(i.suggestion) || print(io, " (", i.suggestion, ")")
    isempty(i.context) || print(io, " [", i.context, "]")
    return nothing
end

function Base.showerror(
    io::IO, e::Union{InconsistentModel,InconsistentSolution,ParsingError}
)
    print(io, nameof(typeof(e)), ": ", e.reason)
    for (k, i) in enumerate(e.issues)
        print(io, "\n  ", k, ". ")
        show(io, MIME"text/plain"(), i)
    end
    isempty(e.context) || print(io, "\n  context: ", e.context)
    return nothing
end

# ---------------------------------------------------------------------------------------
# Traits
# ---------------------------------------------------------------------------------------

"Time dependence of a problem: `Autonomous` or `NonAutonomous`."
abstract type TimeDependence end
"The functions of the problem do not depend on the time explicitly."
struct Autonomous <: TimeDependence end
"The functions of the problem may depend on the time explicitly."
struct NonAutonomous <: TimeDependence end

"Control dependence of a problem: `WithControl` or `ControlFree`."
abstract type ControlDependence end
"The problem has a control."
struct WithControl <: ControlDependence end
"The problem has no control."
struct ControlFree <: ControlDependence end

"Variable dependence of a problem: `WithVariable` or `NoVariable`."
abstract type VariableDependence end
"The problem has an optimisation variable."
struct WithVariable <: VariableDependence end
"The problem has no optimisation variable."
struct NoVariable <: VariableDependence end

"Parameter dependence of a problem: `WithParameter` or `NoParameter`."
abstract type ParameterDependence end
"The problem has a parameter (an extension argument; none in v0.1)."
struct WithParameter <: ParameterDependence end
"The problem has no parameter."
struct NoParameter <: ParameterDependence end

"""
$(TYPEDSIGNATURES)

Whether the problem is autonomous. Methods on trait values here; on models in `Models`.
"""
is_autonomous(::Autonomous) = true
is_autonomous(::NonAutonomous) = false

"""
$(TYPEDSIGNATURES)

Whether the problem is non-autonomous.
"""
is_nonautonomous(x) = !is_autonomous(x)

"""
$(TYPEDSIGNATURES)

Whether the problem has a control.
"""
has_control(::WithControl) = true
has_control(::ControlFree) = false

"""
$(TYPEDSIGNATURES)

Whether the problem has no control.
"""
is_control_free(x) = !has_control(x)

"""
$(TYPEDSIGNATURES)

Whether the problem has an optimisation variable.
"""
has_variable(::WithVariable) = true
has_variable(::NoVariable) = false

"""
$(TYPEDSIGNATURES)

Whether the problem has a parameter: an extension argument whose
`parameter_dependence` is `WithParameter()` (none of the arguments of v0.1 is one).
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

"""
    map_callback(w, f)

The callback `f` of a cost or of a constraint, transformed by `w`. An object that is data of the
problem, and not a function of the user, has a method that returns it unchanged.
"""
map_callback(w, f) = w(f)

end # module
