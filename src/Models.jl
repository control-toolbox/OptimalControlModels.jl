"""
The model: an immutable, type-stable description of a problem, built from a pre-model,
with its getters, and `PreModel(ocp)` to reopen it.
"""
module Models

using DocStringExtensions: TYPEDEF, TYPEDFIELDS, TYPEDSIGNATURES
using OrderedCollections: OrderedDict
using ..Basics
using ..Basics: Basics, Traits, has_parameter
using ..Basics: reads_time, obsolete_reason, unfit_reason
using ..Arguments
using ..Arguments: is_complex
using ..Times
using ..Dynamics
using ..Dynamics: Dynamics, dynamics_parts
using ..Objective
using ..Objective: term_issues
using ..Objective: Objective, criterion
using ..PreModels
using ..PreModels: part_issues
using ..PreModels: PreModels, PreModel, argument
using ..Arguments: Arguments, parameter_dependence
using ..Constraints
using ..Constraints: assemble_constraints, constraints_issues

export AbstractModel, Model, build, validate
export arguments, time_name, state, control, variable
export state_dimension, state_name, state_components
export control_dimension, control_name, control_components
export variable_dimension, variable_name, variable_components
export times,
    initial_time,
    final_time,
    initial_time_name,
    final_time_name,
    has_fixed_initial_time,
    has_free_initial_time,
    has_fixed_final_time,
    has_free_final_time,
    initial_time_index,
    final_time_index
export time_point, time_points
export dynamics, dynamics_parts, dynamics_declaration, extension_arguments
export objective, criterion, mayer, lagrange, has_mayer_cost, has_lagrange_cost
export constraints,
    constraint_kinds,
    has_constraints,
    constraint_block,
    dim_constraints,
    constraint,
    constraint_labels
export path_constraints_nl,
    boundary_constraints_nl,
    state_constraints_box,
    control_constraints_box,
    variable_constraints_box
export dim_path_constraints_nl,
    dim_boundary_constraints_nl,
    dim_state_constraints_box,
    dim_control_constraints_box,
    dim_variable_constraints_box
export time_dependence, control_dependence, variable_dependence, parameter_dependence
export constraint_rows, constraint_bounds, constraint_function, has_default_label
export definition, has_abstract_definition, expression
export unsupported_members, check_supported
export REFERENCE_KINDS, REFERENCE_TERMS, REFERENCE_DYNAMICS

"""
$(TYPEDEF)

Abstract type of the models of optimal control problems. The getters and the editing functions
apply to its subtypes, which have the fields of a `Model` (except `dynamics_parts`, for which
they have a method) and add methods to `freeze`, `own_parts` and the traits.
"""
abstract type AbstractModel end

"""
$(TYPEDEF)

Immutable description of an optimal control problem, built from a `PreModel` by
`build`. The objects returned by the getters (arguments, blocks with their bound vectors)
are the model's own and must not be mutated; `constraint(ocp, label)` and the component
getters return copies. The traits are type parameters (`TD` time dependence, `CD` control
dependence, `VD` variable dependence, `PD` parameter dependence), so the predicates are
resolved at compile time. Read it with the getters; reopen it with `PreModel(ocp)`.

The type parameters are not part of the API: their number and order may change in any
release. Dispatch on the traits (`time_dependence(ocp)`, …, which are types) or use the predicates.

$(TYPEDFIELDS)
"""
struct Model{
    TD<:TimeDependence,
    CD<:ControlDependence,
    VD<:VariableDependence,
    PD<:ParameterDependence,
    TI<:TimeRegistry,
    S<:StateArgument,
    C<:Union{Nothing,ControlArgument},
    V<:Union{Nothing,VariableArgument},
    DY<:AbstractDynamics,
    D,
    O<:ObjectiveFunction,
    CS<:NamedTuple,
    DEF<:AbstractDefinition,
    EX<:NamedTuple,
} <: AbstractModel
    "time"
    time::TimeArgument
    "time points"
    times::TI
    "state"
    state::S
    "control (`nothing` when absent)"
    control::C
    "variable (`nothing` when absent)"
    variable::V
    "extension arguments (after `v`), by key, in order of declaration"
    extensions::EX
    "declared dynamics (full or partial), kept for reopening"
    dynamics_declaration::DY
    "assembled in-place dynamics on `1:n`"
    dynamics::D
    "objective"
    objective::O
    "constraint blocks, by kind"
    constraints::CS
    "constraint declarations, by label, kept for reopening"
    constraint_declarations::OrderedDict{Symbol,Any}
    "labels given by default, not by the user"
    default_labels::Set{Symbol}
    "time dependence declared (`nothing` when it is inferred), kept for reopening"
    declared_time_dependence::Union{Nothing,Type{<:TimeDependence}}
    "abstract definition"
    definition::DEF
end

# ---------------------------------------------------------------------------------------
# Callbacks of a pre-model
# ---------------------------------------------------------------------------------------

"A callback of a pre-model: `nothing` stands for those of an unknown type of declaration."
struct Callback
    "the function"
    f::Any
    "whether the time can be one of its arguments"
    path::Bool
    "whether it writes one row per component of the state"
    rows::Bool
end

collect_callbacks(::Nothing) = Callback[]
collect_callbacks(@nospecialize(x)) = Callback[Callback(nothing, true, false)]
collect_callbacks(@nospecialize(d::FullDynamics)) = Callback[Callback(d.f!, true, true)]
function collect_callbacks(d::PartialDynamics)
    return Callback[Callback(last(p), true, false) for p in d.parts]
end
collect_callbacks(@nospecialize(t::MayerTerm)) = Callback[Callback(t.g, false, false)]
collect_callbacks(@nospecialize(t::LagrangeTerm)) = Callback[Callback(t.f0, true, false)]
function collect_callbacks(@nospecialize(o::ObjectiveFunction))
    out = Callback[]
    for t in o.terms
        append!(out, collect_callbacks(t))
    end
    return out
end
collect_callbacks(@nospecialize(d::BoxDeclaration)) = Callback[]
function collect_callbacks(@nospecialize(d::NonlinearDeclaration))
    return Callback[Callback(d.f, has_time(d.kind), false)]
end
# whether the functions of a kind can have the time as an argument
has_time(::AbstractConstraintKind) = true
has_time(::BoundaryConstraint) = false
function collect_callbacks(pre::PreModel)
    out = collect_callbacks(pre.dynamics)
    append!(out, collect_callbacks(pre.objective))
    for d in values(pre.constraints)
        append!(out, collect_callbacks(d))
    end
    return out
end

# What the callbacks say of the time dependence, and whether they all say something.
function _known_time_dependence(pre::PreModel)
    known = Any[reads_time(c.f) for c in collect_callbacks(pre) if c.path]
    # a dynamics without any function does not depend on the time
    some = !isempty(known) || !isnothing(pre.dynamics)
    complete = some && !any(isnothing, known)
    return (any(k -> k === true, known) ? NonAutonomous : Autonomous), complete
end

function _dimensions(pre::PreModel)
    dim(a) = isnothing(a) ? 0 : dimension(a)::Int
    return (state=dim(pre.state), control=dim(pre.control), variable=dim(pre.variable))
end

# ---------------------------------------------------------------------------------------
# Validation and build
# ---------------------------------------------------------------------------------------

const _REQUIRED = (
    (:time, "time!"),
    (:state, "state!"),
    (:dynamics, "dynamics!"),
    (:objective, "objective!"),
    (:time_dependence, "time_dependence!"),
)

"The name of the setter of the dynamics, for this state."
dynamics_setter(state) = "dynamics!"

# the same, with the setter of the dynamics that fits the state
function _required(pre::PreModel)
    setter = dynamics_setter(pre.state)
    return map(r -> first(r) === :dynamics ? (:dynamics, setter) : r, _REQUIRED)
end

"""
    state_issues(state, pre, autonomous)

Inconsistencies between the state and the dynamics, a vector of `Issue`; `autonomous` says
whether the problem is. The fallback is that of a real state.
"""
function state_issues(state::AbstractArgument, pre::PreModel, autonomous::Bool)
    d = pre.dynamics
    return isnothing(d) ? Issue[] : dynamics_issues(d, dimension(state))
end
state_issues(::Nothing, pre::PreModel, autonomous::Bool) = Issue[]

"""
$(TYPEDSIGNATURES)

Every inconsistency of the pre-model, as a vector of `Issue` (empty when `build` would
succeed). Runs the checks of `build` without building.
"""
function validate(pre::PreModel)
    issues = Issue[]
    for (w, setter) in _required(pre)
        w === :time_dependence && !isnothing(time_dependence(pre)) && continue
        is_declared(pre, w) && continue
        suggestion = "call $setter"
        if w === :time_dependence &&
            any(c -> !isnothing(reads_time(c.f)), collect_callbacks(pre))
            suggestion *= ": a function given by hand may depend on the time"
        end
        push!(issues, Issue("$w is not declared"; suggestion, context="build"))
    end
    st, ob, tm, va = pre.state, pre.objective, pre.times, pre.variable
    if !isnothing(st)
        for p in values(pre.parts)
            append!(issues, part_issues(p, st))
        end
        for t in (isnothing(ob) ? () : ob.terms)
            append!(issues, term_issues(t, st))
        end
    end
    append!(issues, state_issues(st, pre, time_dependence(pre) === Autonomous))
    # a value, `WithParameter()`, would count as no parameter
    for (key, a) in pre.extensions
        d = parameter_dependence(a)
        d isa Type{<:ParameterDependence} || push!(
            issues,
            Issue(
                "parameter_dependence of the argument :$key is $(repr(d)), not a type";
                suggestion="return WithParameter or NoParameter, without parentheses",
                context="build",
            ),
        )
    end
    if !isnothing(tm)
        q = isnothing(va) ? 0 : dimension(va)
        p0, pf = initial_point(tm), final_point(tm)
        used = Dict{Int,String}()   # index of the variable => free time using it
        for p in (p0, pf, interior_points(tm)...)
            fix = if p === p0 || p === pf
                "time!(...; replace=true)"
            else
                "time_point!(pre, \"$(name(p))\"; ...; replace=true)"
            end
            if p isa FixedTime
                if p !== p0 && p !== pf && p0 isa FixedTime && pf isa FixedTime
                    a, b = minmax(time_value(p0, nothing), time_value(pf, nothing))
                    a ≤ time_value(p, nothing) ≤ b || push!(
                        issues,
                        Issue(
                            "interior time $(name(p)) = $(time_value(p, nothing)) is outside [$a, $b]";
                            suggestion="move it with $fix",
                            context="times",
                        ),
                    )
                end
                continue
            end
            i = time_index(p)
            if q == 0
                push!(
                    issues,
                    Issue(
                        "time $(name(p)) is free but no variable is declared";
                        suggestion="declare the variable, or fix the time with $fix",
                        context="times",
                    ),
                )
            elseif !(1 ≤ i ≤ q)
                push!(
                    issues,
                    Issue(
                        "time $(name(p)) has index $i, outside the variable of dimension $q";
                        suggestion="update the index with $fix",
                        context="times",
                    ),
                )
            elseif haskey(used, i)
                push!(
                    issues,
                    Issue(
                        "free times $(used[i]) and $(name(p)) share the index $i of the variable";
                        suggestion="give each free time its own component, with $fix",
                        context="times",
                    ),
                )
            else
                used[i] = name(p)
            end
        end
    end
    append!(issues, check_names(declared_names(pre)))
    append!(issues, constraints_issues(pre))
    dims = _dimensions(pre)
    # once per statement: a cost can have two functions
    reasons = unique(
        something(
            obsolete_reason(c.f, dims; rows=c.rows),
            unfit_reason(c.f, pre.state),
            Some(nothing),
        ) for c in collect_callbacks(pre)
    )
    for reason in filter(!isnothing, reasons)
        suggestion = "declare it again, with `replace`"
        push!(issues, Issue(reason; suggestion, context="statements"))
    end
    return issues
end

"""
$(TYPEDSIGNATURES)

Freeze the pre-model into a `Model`. Every inconsistency is reported at once, in a
single `InconsistentModel` exception. With `warn=true` (the default), merged box
constraints are reported by a warning; the editing functions on models (`rebuild`,
`add_constraint`, …) report only the merges that the model edited did not have.
"""
function build(pre::PreModel; warn::Bool=true)
    issues = validate(pre)
    isempty(issues) || throw(InconsistentModel(issues))
    TD = time_dependence(pre)
    CD = isnothing(pre.control) ? ControlFree : WithControl
    VD = isnothing(pre.variable) ? NoVariable : WithVariable
    ext = NamedTuple{Tuple(keys(pre.extensions))}(Tuple(values(pre.extensions)))
    PD = if any(a -> parameter_dependence(a) === WithParameter, values(ext))
        WithParameter
    else
        NoParameter
    end
    def = current_definition(pre.definition, pre)
    blocks = assemble_constraints(pre)
    warn && foreach(b -> _merge_warnings(b, pre), blocks)
    # validate succeeded: the required parts are declared
    return freeze(pre.state::AbstractArgument, pre, (TD, CD, VD, PD), ext, blocks, def)
end

"""
    freeze(state, pre, traits, extensions, blocks, definition)

The model of a pre-model that `validate` accepts. The type of the state gives that of the
model.
"""
function freeze(state::StateArgument, pre, (TD, CD, VD, PD), ext, blocks, def)
    dyn_decl = copy(pre.dynamics::AbstractDynamics)
    dyn = assemble_dynamics(dyn_decl, dimension(state))
    TI, S, C, V = typeof(pre.times),
    typeof(state), typeof(pre.control),
    typeof(pre.variable)
    DY, D, O = typeof(dyn_decl), typeof(dyn), typeof(pre.objective)
    CS, DEF = typeof(blocks), typeof(def)
    return Model{TD,CD,VD,PD,TI,S,C,V,DY,D,O,CS,DEF,typeof(ext)}(
        pre.time,
        pre.times,
        state,
        pre.control,
        pre.variable,
        ext,
        dyn_decl,
        dyn,
        pre.objective,
        blocks,
        PreModels.copy_declarations(pre.constraints),
        copy(pre.default_labels),
        pre.time_dependence,
        def,
    )
end

# Rows declared by several labels (merged box constraints): one warning per row, except
# for those that `known` has (see `_merges`): same kind and component, and at least these
# labels (a constraint removed from a merge does not make a new one).
_merge_warnings(b::AbstractConstraintBlock, pre, known=()) = nothing
function _merge_warnings(b::BoxBlock, pre, known=())
    what = box_argument(block_kind(b))
    a = argument(pre, what)
    for m in _merges(b)
        any(known) do k
            return k.kind === m.kind && k.component == m.component && m.labels ⊆ k.labels
        end && continue
        @warn "box constraints merged on component $(components(a)[m.component]) of the $what: bounds intersected" labels =
            m.labels
    end
    return nothing
end

# The merges of a block: the kind, the component and the labels of each row declared by
# several labels. The component is part of it: the same labels can be merged on one
# component, then on another one after an edit.
_merges(::AbstractConstraintBlock) = []
function _merges(b::BoxBlock)
    kind = kind_symbol(block_kind(b))
    return [
        (kind=kind, component=c, labels=ls) for
        (c, ls) in zip(component_indices(b), row_labels(b)) if length(ls) > 1
    ]
end
_merges(ocp::AbstractModel) = [m for b in values(ocp.constraints) for m in _merges(b)]

"""
$(TYPEDSIGNATURES)

Reopen a model: a pre-model holding its declarations, so that
`build(PreModel(ocp)) == ocp`.
"""
function PreModels.PreModel(ocp::AbstractModel)
    pre = PreModel()
    pre.times = ocp.times
    pre.time = ocp.time
    pre.state = ocp.state
    pre.control = ocp.control
    pre.variable = ocp.variable
    pre.extensions = OrderedDict{Symbol,AbstractArgument}(pairs(ocp.extensions))
    pre.dynamics = copy(ocp.dynamics_declaration)
    pre.objective = ocp.objective
    pre.constraints = PreModels.copy_declarations(ocp.constraint_declarations)
    pre.default_labels = copy(ocp.default_labels)
    pre.definition = ocp.definition
    # when it was inferred, it is inferred again after the next edit
    pre.time_dependence = ocp.declared_time_dependence
    foreach(((k, p),) -> pre.parts[k] = copy(p), pairs(own_parts(ocp)))
    return pre
end

"""
    own_parts(ocp)

The parts of the pre-model (`AbstractPart`) that a model of this type holds, a `NamedTuple` by
key.
"""
own_parts(::Model) = (;)

"What is compared, with the fields of a `Model`, to say that two models of a type are equal."
compared_parts(ocp::AbstractModel) = own_parts(ocp)

function _same_declarations(a::OrderedDict, b::OrderedDict)
    collect(keys(a)) == collect(keys(b)) || return false
    return all(a[k] == b[k] for k in keys(a))
end

"""
Two models are equal when their declarations are equal; functions are compared by
identity.
"""
function Base.:(==)(a::AbstractModel, b::AbstractModel)
    return nameof(typeof(a)) === nameof(typeof(b)) &&
           time_dependence(a) == time_dependence(b) &&
           a.time.name == b.time.name &&
           a.times == b.times &&
           a.state == b.state &&
           a.control == b.control &&
           a.variable == b.variable &&
           a.extensions == b.extensions &&
           a.dynamics_declaration == b.dynamics_declaration &&
           a.objective == b.objective &&
           _same_declarations(a.constraint_declarations, b.constraint_declarations) &&
           a.definition == b.definition &&
           isequal(compared_parts(a), compared_parts(b))
end

function Base.hash(m::AbstractModel, h::UInt)
    h = hash(compared_parts(m), hash(nameof(typeof(m)), h))
    for x in (
        time_dependence(m),
        m.time.name,
        m.times,
        m.state,
        m.control,
        m.variable,
        m.dynamics_declaration,
        m.objective,
        m.definition,
        m.extensions,
    )
        h = hash(x, h)
    end
    for (k, d) in m.constraint_declarations
        h = hash(d, hash(k, h))
    end
    return h
end

# ---------------------------------------------------------------------------------------
# Traits
# ---------------------------------------------------------------------------------------

"Time dependence of the model: `Autonomous` or `NonAutonomous`, a type."
Basics.time_dependence(::Model{TD}) where {TD} = TD
"Control dependence of the model: `WithControl` or `ControlFree`, a type."
Basics.control_dependence(::Model{TD,CD}) where {TD,CD} = CD
"Variable dependence of the model: `WithVariable` or `NoVariable`, a type."
Basics.variable_dependence(::Model{TD,CD,VD}) where {TD,CD,VD} = VD
"Parameter dependence of the model: `WithParameter` or `NoParameter`, a type."
Arguments.parameter_dependence(::Model{TD,CD,VD,PD}) where {TD,CD,VD,PD} = PD

Basics.time_dependence(::Type{<:Model{TD}}) where {TD} = TD
Basics.control_dependence(::Type{<:Model{TD,CD}}) where {TD,CD} = CD
Basics.variable_dependence(::Type{<:Model{TD,CD,VD}}) where {TD,CD,VD} = VD
Arguments.parameter_dependence(::Type{<:Model{TD,CD,VD,PD}}) where {TD,CD,VD,PD} = PD

# Every model has the traits of CTBase. The predicates check what the methods of another type of
# model return: with a value, `Autonomous()`, they would all be false.
const _ModelOrType = Union{AbstractModel,Type{<:AbstractModel}}
Traits.has_time_dependence_trait(::_ModelOrType) = true
Traits.has_control_dependence_trait(::_ModelOrType) = true
Traits.has_variable_dependence_trait(::_ModelOrType) = true
@inline function _trait(accessor::A, m, ::Type{F}) where {A,F}
    d = accessor(m)
    d isa Type{<:F} || _not_a_trait(accessor, m, d)
    return d
end
@noinline function _not_a_trait(accessor, m, d)
    T = m isa Type ? m : typeof(m)
    return throw(
        IncorrectArgument(
            "$(nameof(accessor)) of a $(nameof(T)) is not a type";
            got=repr(d),
            suggestion="return the type, without parentheses",
            context="traits of a model",
        ),
    )
end
for (f, accessor, F, T) in (
    (:is_autonomous, :time_dependence, :TimeDependence, :Autonomous),
    (:is_nonautonomous, :time_dependence, :TimeDependence, :NonAutonomous),
    (:has_control, :control_dependence, :ControlDependence, :WithControl),
    (:is_control_free, :control_dependence, :ControlDependence, :ControlFree),
    (:has_variable, :variable_dependence, :VariableDependence, :WithVariable),
    (:has_parameter, :parameter_dependence, :ParameterDependence, :WithParameter),
)
    @eval Basics.$f(m::_ModelOrType) = _trait($accessor, m, $F) === $T
end

# ---------------------------------------------------------------------------------------
# Arguments
# ---------------------------------------------------------------------------------------

"""
The arguments of path-shape callbacks, in order: `(time, state, control, variable)`,
`nothing` for an absent one, then the extension arguments, in order of declaration.
"""
function arguments(ocp::AbstractModel)
    return (ocp.time, ocp.state, ocp.control, ocp.variable, values(ocp.extensions)...)
end

"""
$(TYPEDSIGNATURES)

The argument `key` (`:time`, `:state`, `:control`, `:variable`, or the key of an extension
argument), or `nothing` when absent.
"""
@inline function PreModels.argument(ocp::AbstractModel, key::Symbol)
    key === :time && return ocp.time
    key === :state && return ocp.state
    key === :control && return ocp.control
    key === :variable && return ocp.variable
    return haskey(ocp.extensions, key) ? getfield(ocp.extensions, key) : nothing
end

"The extension arguments, a `NamedTuple` by key, in order of declaration."
extension_arguments(ocp::AbstractModel) = ocp.extensions

"Name of the time."
time_name(ocp::AbstractModel) = name(ocp.time)
"State argument."
state(ocp::AbstractModel) = ocp.state
"Control argument, or `nothing`."
control(ocp::AbstractModel) = ocp.control
"Variable argument, or `nothing`."
variable(ocp::AbstractModel) = ocp.variable

"Dimension ``n`` of the state."
state_dimension(ocp::AbstractModel) = dimension(ocp.state)
"Name of the state."
state_name(ocp::AbstractModel) = name(ocp.state)
"Component names of the state."
state_components(ocp::AbstractModel) = collect(components(ocp.state))

_dim(::Nothing) = 0
_dim(a::AbstractArgument) = dimension(a)
_name(::Nothing) = ""
_name(a::AbstractArgument) = name(a)
_comps(::Nothing) = String[]
_comps(a::AbstractArgument) = collect(components(a))

"Dimension ``m`` of the control (`0` when absent)."
control_dimension(ocp::AbstractModel) = _dim(ocp.control)
"Name of the control (`\"\"` when absent)."
control_name(ocp::AbstractModel) = _name(ocp.control)
"Component names of the control (`String[]` when absent)."
control_components(ocp::AbstractModel) = _comps(ocp.control)
"Dimension ``q`` of the variable (`0` when absent)."
variable_dimension(ocp::AbstractModel) = _dim(ocp.variable)
"Name of the variable (`\"\"` when absent)."
variable_name(ocp::AbstractModel) = _name(ocp.variable)
"Component names of the variable (`String[]` when absent)."
variable_components(ocp::AbstractModel) = _comps(ocp.variable)

# ---------------------------------------------------------------------------------------
# Times
# ---------------------------------------------------------------------------------------

"Time-point registry."
times(ocp::AbstractModel) = ocp.times

function _fixed_value(p::FixedTime, which)
    return p.value
end
function _fixed_value(p::FreeTime, which)
    return throw(
        PreconditionError(
            "the $which time is free";
            suggestion="pass the value of the variable: $(which)_time(ocp, v)",
            context="$(which)_time",
        ),
    )
end

"""
    initial_time(ocp)
    initial_time(ocp, v)

Initial time: its value when fixed; with the variable value `v`, its value whether
fixed or free.
"""
initial_time(ocp::AbstractModel) = _fixed_value(initial_point(ocp.times), "initial")
function initial_time(ocp::AbstractModel, v)
    return (p=initial_point(ocp.times); time_value(p, _check_v(ocp, p, v)))
end

"""
    final_time(ocp)
    final_time(ocp, v)

Final time: its value when fixed; with the variable value `v`, its value whether fixed
or free.
"""
final_time(ocp::AbstractModel) = _fixed_value(final_point(ocp.times), "final")
function final_time(ocp::AbstractModel, v)
    return (p=final_point(ocp.times); time_value(p, _check_v(ocp, p, v)))
end

# The value of the variable: of length q, a scalar only when q = 1 (spec § Callback
# conventions). It is read, so checked, only for a free time.
@inline _check_v(ocp::AbstractModel, p, v) = v
@inline function _check_v(ocp::AbstractModel, ::FreeTime, v::Real)
    variable_dimension(ocp) ≤ 1 || throw(
        IncorrectArgument(
            "scalar value given for a variable of dimension $(variable_dimension(ocp))";
            suggestion="pass the vector of the variable",
            context="initial_time, final_time",
        ),
    )
    return v
end
@inline function _check_v(ocp::AbstractModel, ::FreeTime, v::AbstractVector)
    length(v) == variable_dimension(ocp) || throw(
        IncorrectArgument(
            "vector of length $(length(v)) given for a variable of dimension $(variable_dimension(ocp))";
            suggestion="pass the whole variable",
            context="initial_time, final_time",
        ),
    )
    return v
end

"All time points, a tuple: initial and final first, then the interior ones."
function time_points(ocp::AbstractModel)
    return (initial_point(ocp.times), final_point(ocp.times), interior_points(ocp.times)...)
end

"""
$(TYPEDSIGNATURES)

The time point named `name` (`"t0"`, `"tf"`, or an interior point). With a constant
symbol, the result is inferred.
"""
@inline function time_point(ocp::AbstractModel, name::Union{String,Symbol})
    p = find_point(ocp.times, Symbol(name))
    isnothing(p) && _no_time_point(name)
    return p
end
@noinline _no_time_point(name) = throw(
    PreconditionError(
        "no time point named \"$name\"";
        suggestion="see time_points(ocp)",
        context="time_point",
    ),
)

"Name of the initial time point."
initial_time_name(ocp::AbstractModel) = name(initial_point(ocp.times))
"Name of the final time point."
final_time_name(ocp::AbstractModel) = name(final_point(ocp.times))
"Whether the initial time is fixed."
has_fixed_initial_time(ocp::AbstractModel) = is_fixed(initial_point(ocp.times))
"Whether the initial time is free."
has_free_initial_time(ocp::AbstractModel) = is_free(initial_point(ocp.times))
"Whether the final time is fixed."
has_fixed_final_time(ocp::AbstractModel) = is_fixed(final_point(ocp.times))
"Whether the final time is free."
has_free_final_time(ocp::AbstractModel) = is_free(final_point(ocp.times))
"Index in the variable of a free initial time."
initial_time_index(ocp::AbstractModel) = time_index(initial_point(ocp.times))
"Index in the variable of a free final time."
final_time_index(ocp::AbstractModel) = time_index(final_point(ocp.times))

# ---------------------------------------------------------------------------------------
# Dynamics and objective
# ---------------------------------------------------------------------------------------

"The in-place dynamics `f!(dx, t, x, u, v)` on `1:n`, assembled from its pieces."
dynamics(ocp::AbstractModel) = ocp.dynamics
"The declared dynamics (a form: `FullDynamics`, `PartialDynamics`, …), as given to `dynamics!`."
dynamics_declaration(ocp::AbstractModel) = ocp.dynamics_declaration
"The pieces of the dynamics, as a vector of `rg => f!` pairs (`[1:n => f!]` for full dynamics)."
function Dynamics.dynamics_parts(ocp::Model)
    return dynamics_parts(ocp.dynamics_declaration, state_dimension(ocp))
end
"The objective."
objective(ocp::AbstractModel) = ocp.objective
"The criterion, `:min` or `:max`."
Objective.criterion(ocp::AbstractModel) = criterion(ocp.objective)
"Whether the cost has a Mayer term."
has_mayer_cost(ocp::AbstractModel) = has_term(ocp.objective, MayerTerm)
"Whether the cost has a Lagrange term."
has_lagrange_cost(ocp::AbstractModel) = has_term(ocp.objective, LagrangeTerm)

term_or_throw(t, what) = t
function term_or_throw(::Nothing, what)
    return throw(
        PreconditionError(
            "the cost has no $what term";
            suggestion="check with has_$(lowercase(what))_cost first",
            context=lowercase(what),
        ),
    )
end

"The Mayer cost `g(x0, xf, v)`."
mayer(ocp::AbstractModel) = term_or_throw(find_term(ocp.objective, MayerTerm), "Mayer").g
"The Lagrange integrand `f0(t, x, u, v)`."
function lagrange(ocp::AbstractModel)
    return term_or_throw(find_term(ocp.objective, LagrangeTerm), "Lagrange").f0
end

# ---------------------------------------------------------------------------------------
# Constraints
# ---------------------------------------------------------------------------------------

"The `NamedTuple` of constraint blocks, keyed by kind."
constraints(ocp::AbstractModel) = ocp.constraints
"The kinds of constraints present."
constraint_kinds(ocp::AbstractModel) = keys(ocp.constraints)
"Whether constraints of kind `kind` are present."
has_constraints(ocp::AbstractModel, kind::Symbol) = haskey(ocp.constraints, kind)

"Constraint kinds of the reference API, as symbols."
const REFERENCE_KINDS = (:state, :control, :variable, :path, :boundary)
"Cost terms of the reference API, as types."
const REFERENCE_TERMS = (MayerTerm, LagrangeTerm)
"Dynamics forms of the reference API, as types."
const REFERENCE_DYNAMICS = (FullDynamics, PartialDynamics)

# A keyword of unsupported_members as a tuple: one member or a collection of members;
# kinds and arguments are symbols (strings accepted), terms and dynamics are types.
function _members(x, key::Symbol, ctx)
    tup = if x isa Union{Symbol,AbstractString,Type}
        (x,)
    elseif x isa Union{Tuple,AbstractVector,AbstractSet}
        Tuple(x)
    else
        throw(
            IncorrectArgument(
                "$key must be a member or a collection of members, got $(repr(x))";
                got=repr(x),
                expected="a member, or a tuple, vector or set of members",
                suggestion="give $key as one member or a collection of members",
                context=ctx,
            ),
        )
    end
    if key in (:kinds, :arguments)
        all(y -> y isa Union{Symbol,AbstractString}, tup) || throw(
            IncorrectArgument(
                "$key must be symbols or strings, got $(repr(x))";
                got=repr(x),
                expected="symbols or strings",
                suggestion="give $key as symbols, for example (:path, :boundary)",
                context=ctx,
            ),
        )
        return map(Symbol, tup)
    end
    all(y -> y isa Type, tup) || throw(
        IncorrectArgument(
            "$key must be types, got $(repr(x))";
            got=repr(x),
            expected="types",
            suggestion="give $key as types, for example (MayerTerm, LagrangeTerm)",
            context=ctx,
        ),
    )
    return tup
end

"""
$(TYPEDSIGNATURES)

The members of `ocp` that a consumer handling only `kinds` (constraint kinds, symbols),
`terms` (cost term types), `dynamics` (dynamics form types) and `arguments` (keys of
extension arguments) does not know, as a vector of issues; empty when the consumer
handles the whole model. Each keyword is one member or a collection of members, and
replaces its default: the reference API (`REFERENCE_KINDS`, `REFERENCE_TERMS`,
`REFERENCE_DYNAMICS`, no extension argument). To add to it, splat the default:
`kinds=(OptimalControlModels.REFERENCE_KINDS..., :interior)`.

The reference getters (`dim_path_constraints_nl`, `mayer`, `lagrange`, `dynamics`, …)
only see the reference families: a model whose constraints are all of an extension kind
has `dim_*` equal to 0. A consumer therefore checks a model before reading it, with
`check_supported`, which throws, or with this function.
"""
function unsupported_members(
    ocp::AbstractModel;
    kinds=REFERENCE_KINDS,
    terms=REFERENCE_TERMS,
    dynamics=REFERENCE_DYNAMICS,
    arguments=(),
)
    ctx = "unsupported_members"
    kinds, terms = _members(kinds, :kinds, ctx), _members(terms, :terms, ctx)
    dynamics, arguments = _members(dynamics, :dynamics, ctx),
    _members(arguments, :arguments, ctx)
    issues = Issue[]
    for k in constraint_kinds(ocp)
        k in kinds || push!(
            issues,
            Issue(
                "constraints of kind :$k are not supported";
                suggestion="handle the kind :$k, or reject the model",
                context=ctx,
            ),
        )
    end
    for t in Objective.terms(objective(ocp))
        any(T -> t isa T, terms) || push!(
            issues,
            Issue(
                "cost term $(nameof(typeof(t))) is not supported";
                suggestion="handle the cost term $(nameof(typeof(t))), or reject the model",
                context=ctx,
            ),
        )
    end
    d = dynamics_declaration(ocp)
    any(T -> d isa T, dynamics) || push!(
        issues,
        Issue(
            "dynamics form $(nameof(typeof(d))) is not supported";
            suggestion="handle the dynamics form $(nameof(typeof(d))), or reject the model",
            context=ctx,
        ),
    )
    for k in keys(extension_arguments(ocp))
        k in arguments || push!(
            issues,
            Issue(
                "extension argument :$k is not supported";
                suggestion="handle the extension argument :$k, or reject the model",
                context=ctx,
            ),
        )
    end
    return issues
end

"""
$(TYPEDSIGNATURES)

Throw an `IncorrectArgument` listing the members of `ocp` that a consumer handling only
`kinds`, `terms`, `dynamics` and `arguments` does not know (see `unsupported_members`,
same keywords and defaults: each replaces the reference API for its family); return
`nothing` when it handles the whole model.

```julia
check_supported(ocp)                                                 # reference API only
check_supported(ocp; kinds=(OptimalControlModels.REFERENCE_KINDS..., :interior))
```
"""
function check_supported(
    ocp::AbstractModel;
    kinds=REFERENCE_KINDS,
    terms=REFERENCE_TERMS,
    dynamics=REFERENCE_DYNAMICS,
    arguments=(),
)
    issues = unsupported_members(
        ocp; kinds=kinds, terms=terms, dynamics=dynamics, arguments=arguments
    )
    isempty(issues) && return nothing
    return throw(
        IncorrectArgument(
            "the model has members this consumer does not handle: " *
            join((i.msg for i in issues), "; ");
            suggestion="handle them, or refuse the model",
            context="check_supported",
        ),
    )
end

"""
$(TYPEDSIGNATURES)

The block of kind `kind`; an empty block of dimension 0 when the kind is absent.
"""
@inline function constraint_block(ocp::AbstractModel, kind::Symbol)
    return if haskey(ocp.constraints, kind)
        getfield(ocp.constraints, kind)
    else
        _empty_block(Val(kind))
    end
end

# `constraint_kind` throws for an unknown symbol; with a constant symbol it folds.
@inline _empty_block(v::Val) = empty_block(constraint_kind(v))

"Dimension of the constraints of kind `kind` (0 when absent)."
@inline dim_constraints(ocp::AbstractModel, kind::Symbol) =
    _dim_constraints(ocp.constraints, Val(kind))

# The kinds present `K` and the kind `k` are type parameters: the test folds at compile
# time, also on Julia 1.10.
@inline function _dim_constraints(cs::NamedTuple{K}, ::Val{k}) where {K,k}
    if k in K
        return dimension(getfield(cs, k))
    else
        constraint_kind(Val(k))   # an unknown kind throws
        return 0
    end
end

"""
$(TYPEDSIGNATURES)

The declaration of the constraint `label`: its kind, bounds, and `f` or `rg`.
"""
function constraint(ocp::AbstractModel, label::Symbol)
    return copy(_declaration(ocp.constraint_declarations, label, "constraint"))
end

function _declaration(ds, label::Symbol, context)
    haskey(ds, label) || _throw_no_constraint(label, context)
    return ds[label]
end

@noinline function _throw_no_constraint(label::Symbol, context)
    return throw(
        PreconditionError(
            "no constraint labelled :$label";
            suggestion="see constraint_labels",
            context=context,
        ),
    )
end

# `g(block, rows)` for the block that holds the constraint `label` and the rows of the label
# in it. The label is searched in the blocks, a tuple of known types, and its declaration,
# whose type is not known, is not read: every call is static, so that a compiled program
# (`juliac --trim=safe`) can read a constraint by its label.
function _with_block(g::G, ocp::AbstractModel, label::Symbol, context) where {G}
    haskey(ocp.constraint_declarations, label) || _throw_no_constraint(label, context)
    return _search_rows(g, label, context, values(ocp.constraints), ())
end

# The blocks with a table `rows` first (the test folds); those of an extension that has methods
# in its place are kept in `others`, and read only if the label is not found before.
@inline function _has_table(::B) where {B}
    return hasfield(B, :rows) && fieldtype(B, :rows) <: AbstractDict{Symbol}
end
@inline function _search_rows(g::G, label, context, blocks::Tuple, others::Tuple) where {G}
    b, rest = first(blocks), Base.tail(blocks)
    _has_table(b) || return _search_rows(g, label, context, rest, (others..., b))
    haskey(b.rows, label) && return g(b, rows(b, label))
    return _search_rows(g, label, context, rest, others)
end
@inline function _search_rows(g::G, label, context, ::Tuple{}, others::Tuple) where {G}
    return _search_labels(g, label, context, others...)
end
@inline function _search_labels(g::G, label, context, b, rest...) where {G}
    any(ls -> label in ls, row_labels(b)) && return g(b, rows(b, label))
    return _search_labels(g, label, context, rest...)
end
@noinline function _search_labels(g::G, label, context) where {G}
    return throw(
        PreconditionError(
            "no block has rows for the constraint :$label";
            suggestion="add methods of rows and row_labels for the block of its kind",
            context=context,
        ),
    )
end

"""
$(TYPEDSIGNATURES)

Where the constraint `label` is, `(kind, indices)`: for a box, the components bounded, in
the order declared; otherwise, its rows in `constraint_block(ocp, kind)`.
"""
function constraint_rows(ocp::AbstractModel, label::Symbol)
    return _with_block(_rows_of, ocp, label, "constraint_rows")
end
function _rows_of(b, r)
    kind = kind_symbol(block_kind(b))::Symbol
    # a copy, of a type known to the compiler whatever the type of the block
    return (kind, Vector{Int}(b isa BoxBlock ? component_indices(b)[r] : r)::Vector{Int})
end

"""
$(TYPEDSIGNATURES)

The bounds `(lb, ub)` of the constraint `label` in the model, two vectors. For a box, they
are the bounds after the intersection with the other boxes on the same components; the
bounds as declared are those of `constraint(ocp, label)`.
"""
function constraint_bounds(ocp::AbstractModel, label::Symbol)
    return _with_block(_bounds_of, ocp, label, "constraint_bounds")
end
_bounds_of(b, r) = (lower_bounds(b)[r], upper_bounds(b)[r])

"""
$(TYPEDSIGNATURES)

The constraint `label` as a function that returns its value: a scalar when the constraint
has one row, a vector otherwise. It takes the arguments of the callbacks of its kind:
`(t, x, u, v)` for a path constraint, `(x0, xf, v)` for a boundary constraint. The function
of a box takes `(t, x, u, v)` when the argument bounded depends on time (state, control),
and `(x0, xf, v)` otherwise (variable). Extension arguments come last.

The callbacks write in a vector whose number type is that of the arguments, promoted to a
floating-point type: with data of a higher precision inside a callback, pass arguments of
this precision.
"""
function constraint_function(ocp::AbstractModel, label::Symbol)
    d = _declaration(ocp.constraint_declarations, label, "constraint_function")
    return constraint_function(declaration_kind(d), d, ocp)
end

# f!(val, args...), in place, as a function of args that returns val, of length D (in the
# type: a scalar or a vector)
# The value is real: with a complex state (C), the number type is the real one of the arguments.
struct _Value{D,C,F} <: Function
    f!::F
end
function constraint_value(f!::F, d, ocp) where {F}
    return _Value{dimension(d),is_complex(ocp.state),F}(f!)
end

function (c::_Value{D,C})(args::Vararg{Any,N}) where {D,C,N}
    val = _written(c.f!, Val(C), D, args...)
    return D == 1 ? val[1] : val
end
# the vector of length n that `f!` writes
@inline function _written(f!::F, ::Val{C}, n, args::Vararg{Any,N}) where {F,C,N}
    T = float(promote_type(map(number_type, args)...))
    val = Vector{C ? real(T) : T}(undef, n)
    f!(val, args...)
    return val
end
number_type(::Nothing) = Bool
number_type(a::Number) = typeof(a)
function number_type(a)   # an abstract element type: that of the values
    T = eltype(a)
    return isconcretetype(T) ? T : mapreduce(typeof, promote_type, a; init=Bool)
end

# components `indices` of the argument number `position`
struct _Components{R} <: Function
    position::Int
    indices::R
end

(c::_Components)(args::Vararg{Any,N}) where {N} = args[c.position][c.indices]

"""
    constraint_function(kind, d, ocp)

The function of the declaration `d`, of kind `kind`, returned by
`constraint_function(ocp, label)`. By default, the field `f` of the declaration, in place,
made out of place. A kind of an extension whose declarations have no field `f` adds a
method.
"""
function constraint_function(
    kind::AbstractConstraintKind, d::AbstractConstraintDeclaration, ocp::AbstractModel
)
    hasproperty(d, :f) || Constraints._missing_method(:constraint_function, kind)
    return constraint_value(d.f, d, ocp)
end
function constraint_function(kind::AbstractBoxKind, d::BoxDeclaration, ocp::AbstractModel)
    what = box_argument(kind)
    a = argument(ocp, what)
    rg = constraint_range(d, dimension(a))
    # (t, x, u, v, e...) or (x0, xf, v, e...)
    order = if is_time_dependent(a)
        (:time, :state, :control, :variable, keys(ocp.extensions)...)
    else
        (:initial, :final, :variable, keys(ocp.extensions)...)
    end
    position = findfirst(==(what), order)::Int
    return _Components(position, length(rg) == 1 ? first(rg) : rg)
end

"""
$(TYPEDSIGNATURES)

Whether the label of the constraint `label` was given by default (`constraint!` without
`label`), and not by the user. Two models that differ only by this are equal.
"""
function has_default_label(ocp::AbstractModel, label::Symbol)
    _declaration(ocp.constraint_declarations, label, "has_default_label")
    return label in ocp.default_labels
end
function has_default_label(pre::PreModel, label::Symbol)
    _declaration(pre.constraints, label, "has_default_label")
    return label in pre.default_labels
end

"All constraint labels, in declaration order."
constraint_labels(ocp::AbstractModel) = collect(keys(ocp.constraint_declarations))

for (f, k) in (
    (:path_constraints_nl, :path),
    (:boundary_constraints_nl, :boundary),
    (:state_constraints_box, :state),
    (:control_constraints_box, :control),
    (:variable_constraints_box, :variable),
)
    dimf = Symbol(:dim_, f)
    @eval begin
        "The block of `:$($(QuoteNode(k)))` constraints (empty when absent)."
        $f(ocp::AbstractModel) = constraint_block(ocp, $(QuoteNode(k)))
        "The dimension of the `:$($(QuoteNode(k)))` constraints (0 when absent)."
        $dimf(ocp::AbstractModel) = dim_constraints(ocp, $(QuoteNode(k)))
    end
end

# Labels may be given as strings, as in the setters and the editing functions.
for f in (
    :constraint,
    :constraint_rows,
    :constraint_bounds,
    :constraint_function,
    :has_default_label,
)
    @eval $f(ocp::AbstractModel, label::AbstractString) = $f(ocp, Constraints._label(label))
end
function has_default_label(pre::PreModel, l::AbstractString)
    return has_default_label(pre, Constraints._label(l))
end

# ---------------------------------------------------------------------------------------
# Definition
# ---------------------------------------------------------------------------------------

"The abstract definition."
definition(ocp::AbstractModel) = copy(ocp.definition)
"Whether the model has an abstract definition."
has_abstract_definition(ocp::AbstractModel) = !is_empty_definition(ocp.definition)
is_empty_definition(d::AbstractDefinition) = d isa EmptyDefinition

"""
    expression(ocp)
    expression(definition)

The abstract definition as a Julia expression (a copy), or `nothing` when there is none.
Also for a pre-model. A definition type of an extension adds a method when it has an
expression.
"""
expression(::AbstractDefinition) = nothing
expression(ocp::AbstractModel) = expression(ocp.definition)
expression(pre::PreModel) = expression(definition(pre))

# ---------------------------------------------------------------------------------------
# Reading a pre-model: the getters of a model, `nothing` for what is not declared
# ---------------------------------------------------------------------------------------

"Time-point registry of the pre-model, or `nothing`."
times(pre::PreModel) = pre.times
"Name of the time, or `nothing`."
function time_name(pre::PreModel)
    t = pre.time
    return isnothing(t) ? nothing : name(t)
end
"State of the pre-model, or `nothing`."
state(pre::PreModel) = pre.state
"Control of the pre-model, or `nothing`."
control(pre::PreModel) = pre.control
"Variable of the pre-model, or `nothing`."
variable(pre::PreModel) = pre.variable
"Dimension of the state of the pre-model, or `nothing` when the state is not declared."
function state_dimension(pre::PreModel)
    a = pre.state
    return isnothing(a) ? nothing : dimension(a)
end
"Dimension of the control of the pre-model, 0 without control, as for a model."
function control_dimension(pre::PreModel)
    a = pre.control
    return isnothing(a) ? 0 : dimension(a)
end
"Dimension of the variable of the pre-model, 0 without variable, as for a model."
function variable_dimension(pre::PreModel)
    a = pre.variable
    return isnothing(a) ? 0 : dimension(a)
end
"The extension arguments of the pre-model, a `NamedTuple` by key, in order of declaration."
function extension_arguments(pre::PreModel)
    return NamedTuple{Tuple(keys(pre.extensions))}(Tuple(values(pre.extensions)))
end
"Time points of the pre-model (initial, final, interior), a tuple, or `nothing` without `time!`."
function time_points(pre::PreModel)
    reg = pre.times
    isnothing(reg) && return nothing
    return (initial_point(reg), final_point(reg), interior_points(reg)...)
end
"The time point `name` of the pre-model, or `nothing`."
function time_point(pre::PreModel, nm::Union{String,Symbol})
    reg = pre.times
    return isnothing(reg) ? nothing : find_point(reg, Symbol(nm))
end
"The declared dynamics of the pre-model (a form), or `nothing`."
dynamics_declaration(pre::PreModel) = pre.dynamics
"Objective of the pre-model, or `nothing`."
objective(pre::PreModel) = pre.objective
"""
Time dependence of the pre-model: non-autonomous when a statement contains the time,
otherwise the one declared, otherwise autonomous when all the functions that could depend on
the time come from statements, otherwise `nothing`.
"""
function Basics.time_dependence(pre::PreModel)::Union{Nothing,Type{<:TimeDependence}}
    known, complete = _known_time_dependence(pre)
    known === NonAutonomous && return known
    td = pre.time_dependence
    return isnothing(td) && complete ? known : td
end
"Abstract definition of the pre-model (`EmptyDefinition()` when none)."
definition(pre::PreModel) = copy(current_definition(pre.definition, pre))
"Labels of the constraints of the pre-model, in declaration order."
constraint_labels(pre::PreModel) = collect(keys(pre.constraints))
"A copy of the declaration of the constraint `label`, or `nothing`."
function constraint(pre::PreModel, label::Symbol)
    d = get(pre.constraints, label, nothing)
    return isnothing(d) ? nothing : copy(d)
end
function constraint(pre::PreModel, label::AbstractString)
    return constraint(pre, Constraints._label(label))
end

end # module
