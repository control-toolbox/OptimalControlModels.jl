"""
The pre-model: a mutable description of a problem, written with setters and edited at
any time, then frozen by `build`.
"""
module PreModels

using DocStringExtensions: TYPEDEF, TYPEDFIELDS, TYPEDSIGNATURES
using OrderedCollections: OrderedDict
using ..Basics
using ..Arguments
using ..Arguments: implicit_names
using ..Times
using ..Dynamics
using ..Objective
using ..Objective: cost_term, is_cost

export current_definition
export PreModel, AbstractDefinition, EmptyDefinition, ExpressionDefinition
export time!,
    state!, control!, variable!, dynamics!, objective!, time_dependence!, definition!
export is_declared, declared_names, argument, time_point!
export argument!, remove_argument!, remove_control!, remove_variable!, remove_time_point!

# ---------------------------------------------------------------------------------------
# Definitions
# ---------------------------------------------------------------------------------------

"""
$(TYPEDEF)

Abstract type of an abstract definition of a problem (for instance an expression
produced by a parser that targets the functional API). OCM stores it and never
interprets it.
"""
abstract type AbstractDefinition end

"No abstract definition."
struct EmptyDefinition <: AbstractDefinition end

"The definition, once a setter has declared or removed the interior time `name`."
without_time(d::AbstractDefinition, name::String) = d

"""
$(TYPEDEF)

A part of a problem that a `Model` does not have, stored in a pre-model under a key. A subtype
implements `copy`, `==` and `hash`, and, as needed, `part_names` and `part_issues`.
"""
abstract type AbstractPart end

"The names that the part declares, as `name => origin` pairs."
part_names(::AbstractPart) = Pair{String,String}[]

"Inconsistencies between the part and the state of the pre-model, a vector of `Issue`."
part_issues(::AbstractPart, state) = Issue[]

"""
    is_part(::Val{key}, state)

Whether `key` is that of a part of the problems with this state, so that it cannot be the key of an
extension argument.
"""
is_part(@nospecialize(k::Val), @nospecialize(state)) = false

"""
    check_dynamics(state, d, setter)

Throws when the form of dynamics `d` (`nothing` for a function) cannot be that of the state.
"""
check_dynamics(@nospecialize(state), @nospecialize(d), setter::String) = nothing

"""
$(TYPEDEF)

An abstract definition given as a Julia expression.

$(TYPEDFIELDS)
"""
struct ExpressionDefinition <: AbstractDefinition
    "the expression (a private copy of the one given)"
    expr::Expr
    ExpressionDefinition(ex::Expr) = new(deepcopy(ex))
end

# Copies of a definition handed out by the getters: an immutable definition is itself; a
# definition holding a mutable object adds a method.
Base.copy(d::AbstractDefinition) = d
Base.copy(d::ExpressionDefinition) = ExpressionDefinition(d.expr)   # the constructor copies
Base.:(==)(a::ExpressionDefinition, b::ExpressionDefinition) = a.expr == b.expr
Base.hash(d::ExpressionDefinition, h::UInt) = hash(d.expr, hash(:ExpressionDefinition, h))

# ---------------------------------------------------------------------------------------
# PreModel
# ---------------------------------------------------------------------------------------

"""
$(TYPEDEF)

Mutable description of an optimal control problem, written with the setters (`time!`,
`state!`, `control!`, `variable!`, `dynamics!`, `objective!`, `constraint!`,
`time_dependence!`, `definition!`, `argument!`) and frozen into a `Model` by `build`.

Its fields are internal: read it with the getters, which have the names of the getters of
a model (`times`, `state`, `objective`, `constraint`, …) and return `nothing` for what is
not declared; write it with the setters and the `remove_*!` functions.

$(TYPEDFIELDS)
"""
mutable struct PreModel
    "time points (initial and final times)"
    times::Union{Nothing,TimeRegistry}
    "time argument"
    time::Union{Nothing,TimeArgument}
    "state"
    state::Union{Nothing,AbstractArgument}
    "control"
    control::Union{Nothing,ControlArgument}
    "variable"
    variable::Union{Nothing,VariableArgument}
    "extension arguments (after `v` in callbacks), by kind"
    extensions::OrderedDict{Symbol,AbstractArgument}
    "dynamics"
    dynamics::Union{Nothing,AbstractDynamics}
    "objective"
    objective::Union{Nothing,ObjectiveFunction}
    "constraint declarations, by label, in declaration order"
    constraints::OrderedDict{Symbol,Any}
    "labels given by default, not by the user"
    default_labels::Set{Symbol}
    "time dependence"
    time_dependence::Union{Nothing,TimeDependence}
    "abstract definition"
    definition::AbstractDefinition
    "parts of other types of problems, by key (see `AbstractPart`)"
    parts::OrderedDict{Symbol,AbstractPart}
end

"""
$(TYPEDSIGNATURES)

A fresh, empty pre-model.
"""
function PreModel()
    return PreModel(
        nothing,
        nothing,
        nothing,
        nothing,
        nothing,
        OrderedDict{Symbol,AbstractArgument}(),
        nothing,
        nothing,
        OrderedDict{Symbol,Any}(),
        Set{Symbol}(),
        nothing,
        EmptyDefinition(),
        OrderedDict{Symbol,AbstractPart}(),
    )
end

"""
$(TYPEDSIGNATURES)

Whether the part `what` of the pre-model is declared: `:time`, `:state`, `:control`,
`:variable`, `:dynamics`, `:objective`, `:time_dependence`, `:definition`, or the kind
symbol of an extension argument.
"""
function is_declared(pre::PreModel, what::Symbol)
    what === :time && return !isnothing(pre.times)
    what === :definition &&
        return !(current_definition(pre.definition, pre) isa EmptyDefinition)
    what in (:state, :control, :variable, :dynamics, :objective, :time_dependence) &&
        return !isnothing(getfield(pre, what))
    return haskey(pre.extensions, what) || haskey(pre.parts, what)
end

"""
$(TYPEDSIGNATURES)

The argument `what` (`:state`, `:control`, `:variable`, or the kind symbol of an
extension argument) of the pre-model, or `nothing` when it is not declared.
"""
function argument(pre::PreModel, what::Symbol)::Union{Nothing,AbstractArgument}
    what === :time && return pre.time
    what === :state && return pre.state
    what === :control && return pre.control
    what === :variable && return pre.variable
    return get(pre.extensions, what, nothing)
end

"""
$(TYPEDSIGNATURES)

Names declared in the pre-model, as `name => origin` pairs, leaving out the declaration
`except` (`:time`, `:state`, …), which is being replaced.
"""
function declared_names(pre::PreModel; except::Union{Nothing,Symbol}=nothing)
    names = Pair{String,String}[]
    ta = pre.time
    if except !== :time && !isnothing(ta)
        push!(names, name(ta) => "time")
    end
    for what in (:state, :control, :variable)
        a = argument(pre, what)
        (what === except || isnothing(a)) && continue
        for nm in argument_names(a)
            push!(names, nm => string(what))
        end
    end
    for (k, a) in pre.extensions
        k === except && continue
        for nm in argument_names(a)
            push!(names, nm => string(k))
        end
    end
    for (k, p) in pre.parts
        except === k || append!(names, part_names(p))
    end
    return names
end

# ---------------------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------------------

function _check_once(pre::PreModel, what::Symbol, replace::Bool, setter::String)
    if is_declared(pre, what) && !replace
        throw(
            PreconditionError(
                "$what is already declared";
                suggestion="call $setter with replace=true to replace it",
                context=setter,
            ),
        )
    end
    return nothing
end

function _require(pre::PreModel, what::Symbol, setter::String, why::String)
    if !is_declared(pre, what)
        throw(
            PreconditionError(
                "$what must be declared before this call ($why)";
                suggestion="call $(what)! first",
                context=setter,
            ),
        )
    end
    return nothing
end

function _check_new_names(pre::PreModel, new::Vector{String}, what::Symbol, setter::String)
    # duplicates inside the new declaration
    issues = check_names([nm => string(what) for nm in new])
    isempty(issues) || throw(
        IncorrectArgument(
            first(issues).reason;
            suggestion="give distinct names to the components",
            context=setter,
        ),
    )
    # clashes with what is already declared
    taken = Dict(declared_names(pre; except=what))
    if what !== :state
        foreach(nm -> taken[nm] = "state", implicit_names(pre.state, new))
    end
    for nm in new
        if haskey(taken, nm)
            throw(
                IncorrectArgument(
                    "name \"$nm\" is already used by the $(taken[nm])";
                    suggestion="choose another name",
                    context=setter,
                ),
            )
        end
    end
    return nothing
end

function _check_dimension(n, what::String, setter::String)
    n isa Integer || throw(
        IncorrectArgument(
            "the dimension of the $what must be an integer";
            got="a $(typeof(n))",
            expected="an integer",
            suggestion="give the dimension as an integer",
            context=setter,
        ),
    )
    n ≥ 1 || throw(
        IncorrectArgument(
            "the dimension of the $what must be at least 1, got $n";
            suggestion="omit the $what instead of giving it dimension 0",
            context=setter,
        ),
    )
    return nothing
end

# A callback must be callable: numbers, arrays, strings and symbols are rejected (a
# function forgotten, or arguments in the wrong order).
function _check_callback(@nospecialize(f), what::String, setter::String)
    f isa Union{Number,AbstractArray,AbstractString,Symbol,Nothing} && throw(
        IncorrectArgument(
            "$what must be a function, got a $(typeof(f))";
            suggestion="give an in-place function (check the order of the arguments)",
            context=setter,
        ),
    )
    return nothing
end

function _check_name(nm::String, what::String, setter::String)
    isempty(nm) && throw(
        IncorrectArgument(
            "empty name for the $what";
            suggestion="give a nonempty name",
            context=setter,
        ),
    )
    return nothing
end

function _argument(T, pre, what::Symbol, n, nm, comps, replace, setter)
    _check_once(pre, what, replace, setter)
    _check_dimension(n, string(what), setter)
    nm = string(nm)
    _check_name(nm, string(what), setter)
    isnothing(comps) ||
        comps isa Union{AbstractVector,Tuple} ||
        throw(
            IncorrectArgument(
                "component names must be a vector or a tuple of names, got a $(typeof(comps))";
                suggestion="write [\"a\", \"b\"], not \"ab\"",
                context=setter,
            ),
        )
    comps = isnothing(comps) ? default_components(nm, n) : string.(collect(comps))
    for c in comps
        _check_name(c, "component of the $what", setter)
    end
    length(comps) == n || throw(
        IncorrectArgument(
            "$(length(comps)) component names given for a $what of dimension $n";
            suggestion="give one name per component",
            context=setter,
        ),
    )
    a = T(nm, comps)
    _check_new_names(pre, argument_names(a), what, setter)
    setfield!(pre, what, a)
    return nothing
end

"""
    current_definition(d, pre)

What the definition `d` still says of the pre-model `pre`: read by the getters, and stored
by `build`. By default, `d` itself; a definition type that can tell which of its parts are
obsolete adds a method.
"""
current_definition(d::AbstractDefinition, pre) = d

# ---------------------------------------------------------------------------------------
# Setters
# ---------------------------------------------------------------------------------------

# Parts of the pre-model that are not extension arguments: their keys are reserved.
const _RESERVED = (
    :time,
    :initial_time,
    :final_time,
    :state,
    :control,
    :variable,
    :dynamics,
    :objective,
    :time_dependence,
    :definition,
    :constraints,
)
function _is_reserved(pre::PreModel, key::Symbol)
    return key in _RESERVED || haskey(pre.parts, key) || is_part(Val(key), pre.state)
end

"""
$(TYPEDSIGNATURES)

Declare the extension argument `a` (a new subtype of `AbstractArgument`, for instance a
parameter) under the key `key`: it comes after the variable in every callback, in order
of declaration. The checks are those of `state!`: once only (`replace=true` to replace
it, at the same position), dimension at least 1, names distinct from every other name of
the problem. The keys of the base parts (`:state`, `:time`, …) are reserved.
"""
function argument!(pre::PreModel, key::Symbol, a::AbstractArgument; replace::Bool=false)
    setter = "argument!(pre, :$key)"
    _is_reserved(pre, key) && throw(
        IncorrectArgument(
            ":$key is reserved for a part of the problem";
            suggestion="use the setter of that part, or another key",
            context=setter,
        ),
    )
    _check_once(pre, key, replace, setter)
    _check_dimension(dimension(a), string(key), setter)
    _check_new_names(pre, argument_names(a), key, setter)
    pre.extensions[key] = a
    return nothing
end

function _check_declared(pre::PreModel, what::Symbol, setter::String)
    is_declared(pre, what) || throw(
        PreconditionError(
            "$what is not declared"; suggestion="nothing to remove", context=setter
        ),
    )
    return nothing
end

"""
$(TYPEDSIGNATURES)

Remove the extension argument `key`. What refers to it is checked again by `build` and
`validate`.
"""
function remove_argument!(pre::PreModel, key::Symbol)
    setter = "remove_argument!(pre, :$key)"
    _is_reserved(pre, key) && throw(
        IncorrectArgument(
            ":$key is not an extension argument";
            suggestion=if key === :control
                "use remove_control!"
            elseif key === :variable
                "use remove_variable!"
            elseif key === :constraints
                "use remove_constraint!"
            else
                "this part is replaced with its setter and replace=true, not removed"
            end,
            context=setter,
        ),
    )
    _check_declared(pre, key, setter)
    delete!(pre.extensions, key)
    return nothing
end

"""
$(TYPEDSIGNATURES)

Remove the control: the problem becomes control-free. What refers to it (box constraints
on the control, callbacks) is checked again by `build` and `validate`.
"""
function remove_control!(pre::PreModel)
    _check_declared(pre, :control, "remove_control!")
    pre.control = nothing
    return nothing
end

"""
$(TYPEDSIGNATURES)

Remove the variable. What refers to it (free times, box constraints on the variable) is
checked again by `build` and `validate`.
"""
function remove_variable!(pre::PreModel)
    _check_declared(pre, :variable, "remove_variable!")
    pre.variable = nothing
    return nothing
end

"""
$(TYPEDSIGNATURES)

Remove the interior time point `name`. Constraints of extension kinds that refer to it
are checked again by `build` and `validate`.
"""
function remove_time_point!(pre::PreModel, name::Union{String,Symbol})
    setter = "remove_time_point!"
    _require(pre, :time, setter, "time points are in the registry of time!")
    reg = pre.times::TimeRegistry
    nm = string(name)
    interior = interior_points(reg)
    s = Symbol(nm)
    haskey(reg.interior, s) || throw(
        PreconditionError(
            "no interior time point \"$nm\"";
            suggestion=if isempty(interior)
                "no interior time point is declared"
            else
                "known: " * join((Times.name(p) for p in interior), ", ")
            end,
            context=setter,
        ),
    )
    pre.times = Times._without_point(reg, s)
    pre.definition = without_time(pre.definition, nm)
    return nothing
end

# Declarations are copied (bounds vectors included) when a pre-model is copied, and when a
# model is built or reopened, so that they share no mutable state (`copy` of a declaration
# has a generic method, field by field).
function _copy_declarations(ds::OrderedDict{Symbol,Any})
    new = OrderedDict{Symbol,Any}()
    for k in keys(ds)
        _store!(new, k, copy(ds[k]))
    end
    return new
end

copy_parts(ps) = OrderedDict{Symbol,AbstractPart}(k => copy(p) for (k, p) in ps)

# the type of a declaration, one for each function, is hidden from the caller
_store!(ds, k::Symbol, @nospecialize(d)) = (ds[k]=d; nothing)

"""
$(TYPEDSIGNATURES)

A copy of the pre-model, sharing no mutable state with it (declarations included);
callbacks are shared.
"""
function Base.copy(pre::PreModel)
    reg = pre.times
    d = pre.dynamics
    return PreModel(
        reg,   # immutable
        pre.time,
        pre.state,
        pre.control,
        pre.variable,
        copy(pre.extensions),
        isnothing(d) ? nothing : copy(d),
        pre.objective,
        _copy_declarations(pre.constraints),
        copy(pre.default_labels),
        pre.time_dependence,
        pre.definition,
        copy_parts(pre.parts),
    )
end

"""
$(TYPEDSIGNATURES)

Declare the state, of dimension `n ≥ 1`, name `name` and component names `components`
(default `[name]` when `n == 1`, `[name₁, …, nameₙ]` otherwise).
"""
function state!(
    pre::PreModel,
    n::Integer,
    name::Union{String,Symbol}="x",
    components=nothing;
    replace::Bool=false,
)
    return _argument(StateArgument, pre, :state, n, name, components, replace, "state!")
end

"""
$(TYPEDSIGNATURES)

Declare the control, of dimension `m ≥ 1`. A problem without control does not call
this setter.
"""
function control!(
    pre::PreModel,
    m::Integer,
    name::Union{String,Symbol}="u",
    components=nothing;
    replace::Bool=false,
)
    return _argument(
        ControlArgument, pre, :control, m, name, components, replace, "control!"
    )
end

"""
$(TYPEDSIGNATURES)

Declare the variable (optimised, constant in time), of dimension `q ≥ 1`. A problem
without variable does not call this setter.
"""
function variable!(
    pre::PreModel,
    q::Integer,
    name::Union{String,Symbol}="v",
    components=nothing;
    replace::Bool=false,
)
    return _argument(
        VariableArgument, pre, :variable, q, name, components, replace, "variable!"
    )
end

function _time_point(pre, nm, value, index, which, setter)
    if isnothing(value) == isnothing(index)
        throw(
            IncorrectArgument(
                "give exactly one of t$which (fixed) and ind$which (free)";
                suggestion="give t$which for a fixed time, or ind$which for a free time",
                context=setter,
            ),
        )
    end
    if !isnothing(value)
        value isa Real || throw(
            IncorrectArgument(
                "t$which must be a real number";
                got="a $(typeof(value))",
                suggestion="give t$which as a real number",
                context=setter,
            ),
        )
        isfinite(value) || throw(
            IncorrectArgument(
                "t$which must be finite";
                got="t$which = $value",
                suggestion="give a finite t$which",
                context=setter,
            ),
        )
        return FixedTime(nm, value)
    end
    _require(pre, :variable, setter, "a free time is a component of the variable")
    q = dimension(pre.variable::VariableArgument)
    index isa Integer && 1 ≤ index ≤ q || throw(
        IncorrectArgument(
            "ind$which = $index is not an index of the variable, of dimension $q";
            got="ind$which = $index",
            expected="an integer in 1:$q",
            suggestion="give the index of a component of the variable",
            context=setter,
        ),
    )
    return FreeTime(nm, Int(index))
end

# A finite time converted to the float type T: an overflow is an error.
function _to_float(T, x, nm, setter)
    y = T(x)
    isfinite(y) || throw(
        IncorrectArgument(
            "$nm = $x overflows $T, the float type of the fixed times";
            suggestion="give the times in a wider type",
            context=setter,
        ),
    )
    return y
end

"""
$(TYPEDSIGNATURES)

Declare the initial and final times. Give exactly one of `t0` (fixed initial time) and
`ind0` (index in the variable of a free initial time), and exactly one of `tf` and
`indf`. A free time requires the variable to be declared first.
"""
function time!(
    pre::PreModel;
    t0=nothing,
    tf=nothing,
    ind0=nothing,
    indf=nothing,
    time_name::Union{String,Symbol}="t",
    replace::Bool=false,
)
    setter = "time!"
    _check_once(pre, :time, replace, setter)
    p0 = _time_point(pre, "t0", t0, ind0, "0", setter)
    pf = _time_point(pre, "tf", tf, indf, "f", setter)
    # fixed times of one problem share one floating-point type
    T = float(promote_type((typeof(p.value) for p in (p0, pf) if p isa FixedTime)..., Bool))
    p0 isa FixedTime && (p0 = FixedTime(p0.name, _to_float(T, p0.value, "t0", setter)))
    pf isa FixedTime && (pf = FixedTime(pf.name, _to_float(T, pf.value, "tf", setter)))
    if p0 isa FixedTime && pf isa FixedTime && !(p0.value < pf.value)
        throw(
            IncorrectArgument(
                "t0 = $(p0.value) must be smaller than tf = $(pf.value)";
                suggestion="give t0 < tf",
                context=setter,
            ),
        )
    end
    if p0 isa FreeTime && pf isa FreeTime && p0.index == pf.index
        throw(
            IncorrectArgument(
                "ind0 and indf must differ";
                suggestion="give different components of the variable for the initial and final times",
                context=setter,
            ),
        )
    end
    tn = string(time_name)
    _check_name(tn, "time", setter)
    _check_new_names(pre, [tn], :time, setter)
    reg = pre.times
    # the interior points kept are checked against the new initial and final times, as
    # time_point! checks a new point
    interior = reg isa TimeRegistry ? reg.interior : NamedTuple()
    for p in values(interior)
        if p isa FixedTime && p0 isa FixedTime && pf isa FixedTime
            a, b = minmax(time_value(p0, nothing), time_value(pf, nothing))
            a ≤ p.value ≤ b || throw(
                IncorrectArgument(
                    "the interior time point $(Times.name(p)) = $(p.value) is outside [$a, $b]";
                    suggestion="move it with time_point!(...; replace=true) or remove it first",
                    context=setter,
                ),
            )
        elseif p isa FreeTime &&
            any(o -> o isa FreeTime && time_index(o) == time_index(p), (p0, pf))
            throw(
                IncorrectArgument(
                    "index $(time_index(p)) of the variable is already the free time $(Times.name(p))";
                    suggestion="give each free time its own component",
                    context=setter,
                ),
            )
        end
    end
    # the fixed interior points kept take the float type of the fixed initial or final time
    if p0 isa FixedTime || pf isa FixedTime
        interior = map(
            p -> if p isa FixedTime
                FixedTime(p.name, _to_float(T, p.value, p.name, setter))
            else
                p
            end, interior
        )
    end
    pre.times = TimeRegistry(p0, pf, interior)
    pre.time = TimeArgument(tn)
    return nothing
end

"""
$(TYPEDSIGNATURES)

Add (or, with `replace=true`, redefine) the interior time point `name` to the
time-point registry: fixed with `t`, or free with `ind`, the index of the time in the
variable. Requires `time!`; the names `t0` and `tf` of the initial and final points are
reserved. Constraints and cost terms of extension kinds refer to time points by name.
"""
function time_point!(
    pre::PreModel, name::Union{String,Symbol}; t=nothing, ind=nothing, replace::Bool=false
)
    setter = "time_point!"
    _require(pre, :time, setter, "interior points come after the initial and final times")
    reg = pre.times::TimeRegistry
    nm = string(name)
    _check_name(nm, "time point", setter)
    nm in (Times.name(initial_point(reg)), Times.name(final_point(reg))) && throw(
        IncorrectArgument(
            "\"$nm\" is the name of the initial or final time";
            suggestion="use time! to change it",
            context=setter,
        ),
    )
    if haskey(reg.interior, Symbol(nm)) && !replace
        throw(
            PreconditionError(
                "time point \"$nm\" is already declared";
                suggestion="call with replace=true to redefine it",
                context=setter,
            ),
        )
    end
    isnothing(t) == isnothing(ind) && throw(
        IncorrectArgument(
            "give exactly one of t (fixed) and ind (free)";
            suggestion="give t for a fixed time, or ind for a free time",
            context=setter,
        ),
    )
    p = if !isnothing(t)
        (t isa Real && isfinite(t)) || throw(
            IncorrectArgument(
                "t must be a finite real number";
                got="t = $t",
                expected="a finite real number",
                suggestion="give t as a finite real number",
                context=setter,
            ),
        )
        p0, pf = initial_point(reg), final_point(reg)
        if p0 isa FixedTime && pf isa FixedTime
            a, b = minmax(time_value(p0, nothing), time_value(pf, nothing))
            a ≤ t ≤ b || throw(
                IncorrectArgument(
                    "t = $t is outside [$a, $b]";
                    got="t = $t",
                    expected="t in [$a, $b]",
                    suggestion="give a time between the initial and final times",
                    context=setter,
                ),
            )
        end
        # the float type of the fixed initial or final time, so that fixed times share one type
        fixed = Tuple(typeof(o.value) for o in (p0, pf) if o isa FixedTime)
        T = isempty(fixed) ? float(typeof(t)) : float(promote_type(fixed...))
        FixedTime(nm, _to_float(T, t, nm, setter))
    else
        _require(pre, :variable, setter, "a free time is a component of the variable")
        q = dimension(pre.variable::VariableArgument)
        (ind isa Integer && 1 ≤ ind ≤ q) || throw(
            IncorrectArgument(
                "ind = $ind is not an index of the variable, of dimension $q";
                got="ind = $ind",
                expected="an integer in 1:$q",
                suggestion="give the index of a component of the variable",
                context=setter,
            ),
        )
        for o in (initial_point(reg), final_point(reg), interior_points(reg)...)
            (o isa FreeTime && time_index(o) == ind && Times.name(o) != nm) && throw(
                IncorrectArgument(
                    "index $ind of the variable is already the free time $(Times.name(o))";
                    suggestion="give each free time its own component",
                    context=setter,
                ),
            )
        end
        FreeTime(nm, Int(ind))
    end
    pre.times = Times._with_point(reg, p)
    pre.definition = without_time(pre.definition, nm)
    return nothing
end

"""
$(TYPEDSIGNATURES)

Declare the full dynamics: `f!(dx, t, x, u, v)` writes ``f(t, x, u, v)`` into `dx`.
"""
function dynamics!(pre::PreModel, f!; replace::Bool=false)
    _check_once(pre, :dynamics, replace, "dynamics!")
    _check_callback(f!, "the dynamics", "dynamics!")
    check_dynamics(pre.state, nothing, "dynamics!")
    pre.dynamics = FullDynamics(f!)
    return nothing
end

# The partial dynamics to add a piece to, by dispatch on the form already declared: a
# partial form is extended; any other form is discarded with `replace=true` only.
_partial(::Nothing, replace, setter) = PartialDynamics()
_partial(d::PartialDynamics, replace, setter) = d
function _partial(d::AbstractDynamics, replace, setter)
    replace || throw(
        PreconditionError(
            "dynamics of form $(nameof(typeof(d))) is already declared";
            suggestion="call with replace=true to discard it and start a partial definition",
            context=setter,
        ),
    )
    return PartialDynamics()
end

"""
$(TYPEDSIGNATURES)

Declare the dynamics in a form given as an `AbstractDynamics` (a form of an extension,
or `FullDynamics(f!)`).
"""
function dynamics!(pre::PreModel, d::AbstractDynamics; replace::Bool=false)
    _check_once(pre, :dynamics, replace, "dynamics!")
    check_dynamics(pre.state, d, "dynamics!")
    pre.dynamics = copy(d)   # the caller's object is not shared
    return nothing
end

"""
$(TYPEDSIGNATURES)

Declare the dynamics on the rows `rg`: an integer `i` (for `i:i`), a range (`1:2`, `1:2:5`)
or a vector of distinct rows (`[1, 3]`). `f!(dx, t, x, u, v)` writes these rows into `dx`,
of length `length(rg)`, in the order of `rg`. The pieces must not overlap, and must cover
`1:n` at build. Requires the state.
"""
function dynamics!(
    pre::PreModel, rg::Union{Integer,AbstractVector{<:Integer}}, f!; replace::Bool=false
)
    setter = "dynamics!"
    _check_callback(f!, "the dynamics", setter)
    _require(pre, :state, setter, "the rows are checked against its dimension")
    check_dynamics(pre.state, nothing, setter)
    r = Dynamics._rows(rg)
    n = dimension(pre.state::StateArgument)
    isempty(r) && throw(
        IncorrectArgument(
            "empty range of rows"; suggestion="give at least one row", context=setter
        ),
    )
    (minimum(r) ≥ 1 && maximum(r) ≤ n) || throw(
        IncorrectArgument(
            "rows $r are outside 1:$n";
            got="$r",
            expected="rows in 1:$n",
            suggestion="give rows of the state, in 1:$n",
            context=setter,
        ),
    )
    allunique(r) || throw(
        IncorrectArgument(
            "rows $r repeat a row"; suggestion="give each row once", context=setter
        ),
    )
    pre.dynamics = _partial(pre.dynamics, replace, setter)
    parts = (pre.dynamics::PartialDynamics).parts
    if replace
        # with replace=true, pieces outside 1:n (left by a change of dimension) and pieces
        # overlapping r are dropped, so that a partial definition can always be repaired
        filter!(
            p ->
                issetequal(first(p), r) ||
                (!isempty(first(p)) && maximum(first(p)) ≤ n && isdisjoint(first(p), r)),
            parts,
        )
    end
    k = findfirst(p -> issetequal(first(p), r), parts)
    if !isnothing(k)
        replace || throw(
            PreconditionError(
                "dynamics on rows $r is already declared";
                suggestion="call with replace=true to replace it",
                context=setter,
            ),
        )
        parts[k] = r => f!
        return nothing
    end
    for (s, _) in parts
        isdisjoint(s, r) || throw(
            IncorrectArgument(
                "rows $r overlap rows $s, already declared";
                suggestion="declare disjoint pieces",
                context=setter,
            ),
        )
    end
    push!(parts, r => f!)
    return nothing
end

# The criterion is stored as `:min` or `:max`; `:MIN` and `:MAX` are accepted.
function _criterion(c::Symbol, setter::String)
    c in (:min, :MIN) && return :min
    c in (:max, :MAX) && return :max
    return throw(
        IncorrectArgument(
            "criterion must be :min or :max, got :$c";
            got=":$c",
            expected=":min or :max",
            suggestion="give :min or :max",
            context=setter,
        ),
    )
end

"""
$(TYPEDSIGNATURES)

Declare the objective: `criterion` is `:min` or `:max` (`:MIN` and `:MAX` are accepted,
and stored in lower case); `mayer` is `g(x0, xf, v)` and
`lagrange` is `f0(t, x, u, v)`, both with a scalar value. At least one is given; both
give a Bolza cost.
"""
function objective!(
    pre::PreModel,
    criterion::Symbol=:min;
    mayer=nothing,
    lagrange=nothing,
    replace::Bool=false,
    others...,
)
    setter = "objective!"
    _check_once(pre, :objective, replace, setter)
    criterion = _criterion(criterion, setter)
    suggestion = cost_suggestion(pre.state)
    for k in keys(others)
        is_cost(Val(k)) ||
            throw(IncorrectArgument("unknown keyword $k"; suggestion, context=setter))
    end
    isnothing(mayer) &&
        isnothing(lagrange) &&
        all(isnothing, values(others)) &&
        throw(IncorrectArgument("no cost given"; suggestion, context=setter))
    isnothing(mayer) || _check_callback(mayer, "mayer", setter)
    isnothing(lagrange) || _check_callback(lagrange, "lagrange", setter)
    more = _other_terms(others, setter)
    ts = (
        (isnothing(mayer) ? () : (MayerTerm(mayer),))...,
        (isnothing(lagrange) ? () : (LagrangeTerm(lagrange),))...,
        more...,
    )
    pre.objective = ObjectiveFunction(criterion, ts)
    return nothing
end

"The costs that `objective!` takes, for its messages. Depends on the type of the state."
cost_suggestion(state) = "give mayer, lagrange, or both"

# the terms given by the keywords of `is_cost`
function _other_terms(others, setter)
    out = Any[]
    for (k, f) in pairs(others)
        isnothing(f) && continue
        _check_callback(f, string(k), setter)
        push!(out, cost_term(Val(k), f))
    end
    return out
end

"""
$(TYPEDSIGNATURES)

Declare the objective with its terms given as `AbstractObjectiveTerm`s (terms of an
extension, or `MayerTerm(g)`, `LagrangeTerm(f0)`): `criterion` is `:min` or `:max`. At
most one term of each type.
"""
function objective!(
    pre::PreModel,
    criterion::Symbol,
    term::AbstractObjectiveTerm,
    terms::AbstractObjectiveTerm...;
    replace::Bool=false,
)
    setter = "objective!"
    _check_once(pre, :objective, replace, setter)
    criterion = _criterion(criterion, setter)
    ts = (term, terms...)
    tn = [Base.typename(typeof(x)).wrapper for x in ts]
    allunique(tn) || throw(
        IncorrectArgument(
            "two terms of the same type";
            suggestion="give one term of each type (find_term reads the first one only)",
            context=setter,
        ),
    )
    pre.objective = ObjectiveFunction(criterion, ts)
    return nothing
end

"""
$(TYPEDSIGNATURES)

Declare whether the problem is autonomous. Required before `build`, with no default, unless
every function that has the time among its arguments comes from a statement of the abstract
syntax: it is then inferred. A statement that contains the time makes the problem
non-autonomous, whatever is declared.
"""
function time_dependence!(pre::PreModel; autonomous::Bool, replace::Bool=false)
    _check_once(pre, :time_dependence, replace, "time_dependence!")
    pre.time_dependence = autonomous ? Autonomous() : NonAutonomous()
    return nothing
end

"""
$(TYPEDSIGNATURES)

Store an abstract definition of the problem. An `Expr` is copied and wrapped in an
`ExpressionDefinition`.
"""
function definition!(pre::PreModel, d::AbstractDefinition; replace::Bool=false)
    _check_once(pre, :definition, replace, "definition!")
    pre.definition = d
    return nothing
end
function definition!(pre::PreModel, ex::Expr; replace::Bool=false)
    # ExpressionDefinition copies: the caller's expression may change, the model must not
    return definition!(pre, ExpressionDefinition(ex); replace=replace)
end

end # module
