"""
Text display of pre-models and models, in mathematical form.
"""
module Display

using DocStringExtensions: TYPEDEF, TYPEDSIGNATURES
using Compat: @compat
using ..Basics
using ..Arguments
using ..Times
using ..Dynamics
using ..Objective
using ..PreModels
using ..Constraints
using ..Models
using ..Definitions
using ..Definitions: formulas
using ..Solutions
using ..Trajectories: Trajectories, AbstractTrajectory, time_grid
using ..Basics: value_size

@compat public show_math, term_text, declaration_text, dynamics_text, definition_text
@compat public DisplayNames,
default_names, path_arguments, endpoint_arguments, shape_arguments, argument_name,
component_names

# ---------------------------------------------------------------------------------------
# Names used in formulas, passed to the display hooks
# ---------------------------------------------------------------------------------------

"""
$(TYPEDEF)

The names of a problem used in formulas (time, time points, arguments and their
components), passed to the display hooks `show_math`, `term_text` and `dynamics_text`.
Its fields are internal: read it with `argument_name`, `component_names`,
`path_arguments`, `endpoint_arguments`, `shape_arguments` and `is_autonomous` (the
functions of an autonomous problem are shown without the time).
"""
struct DisplayNames
    names::Dict{Symbol,String}
    components::Dict{Symbol,Vector{String}}
    extensions::Vector{Pair{String,Bool}}   # name => time dependent, in callback order
    timed::Dict{Symbol,Bool}
    has_control::Bool
    has_variable::Bool
    formulas::Dict{Any,String}              # of the functions made from statements
    autonomous::Bool                        # the time is not an argument of the functions
end
# without the time dependence: not autonomous, the time is shown
function DisplayNames(names, components, extensions, timed, control, variable, formulas)
    return DisplayNames(
        names, components, extensions, timed, control, variable, formulas, false
    )
end

# whether the functions of the problem are shown without the time
Basics.is_autonomous(nm::DisplayNames) = nm.autonomous

_nm(a, default) = isnothing(a) ? default : name(a)
component_strings(a) = isnothing(a) ? String[] : collect(String, components(a))

function _names(
    time,
    times,
    state,
    control,
    variable,
    extensions=nothing,
    formulas=Dict{Any,String}(),
    autonomous=false,
)
    ext = if isnothing(extensions)
        Pair{Symbol,AbstractArgument}[]
    else
        Pair{Symbol,AbstractArgument}[k => a for (k, a) in pairs(extensions)]
    end
    # extension keys first: the keys of the time and of the base arguments win
    names = Dict{Symbol,String}(
        (k => name(a) for (k, a) in ext)...,
        :time => _nm(time, "t"),
        :initial_time => isnothing(times) ? "t0" : name(initial_point(times)),
        :final_time => isnothing(times) ? "tf" : name(final_point(times)),
        :state => _nm(state, "x"),
        :control => _nm(control, "u"),
        :variable => _nm(variable, "v"),
    )
    comps = Dict{Symbol,Vector{String}}(
        (k => collect(String, components(a)) for (k, a) in ext)...,
        :state => component_strings(state),
        :control => component_strings(control),
        :variable => component_strings(variable),
    )
    timed = Dict{Symbol,Bool}(
        (k => is_time_dependent(a) for (k, a) in ext)...,
        :state => true,
        :control => true,
        :variable => false,
    )
    return DisplayNames(
        names,
        comps,
        Pair{String,Bool}[name(a) => is_time_dependent(a) for (_, a) in ext],
        timed,
        !isnothing(control),
        !isnothing(variable),
        formulas,
        autonomous,
    )
end
function _names(pre::PreModel)
    fs = formulas(definition(pre))
    autonomous = time_dependence(pre) === Autonomous
    return _names(
        pre.time,
        pre.times,
        pre.state,
        pre.control,
        pre.variable,
        pre.extensions,
        fs,
        autonomous,
    )
end
# a model type without its traits is shown with the time
function _is_autonomous(ocp)
    return try
        is_autonomous(ocp)
    catch e
        e isa NotImplemented || rethrow()
        false
    end
end
function _names(ocp::AbstractModel)
    fs = formulas(ocp.definition)
    return _names(
        ocp.time,
        ocp.times,
        ocp.state,
        ocp.control,
        ocp.variable,
        ocp.extensions,
        fs,
        _is_autonomous(ocp),
    )
end

"""
$(TYPEDSIGNATURES)

Default names (`t`, `t0`, `tf`, `x`, `u`, `v`, no components), with a control and a
variable: for a block displayed outside a model.
"""
function default_names()
    nm = _names(nothing, nothing, nothing, nothing, nothing)
    return DisplayNames(
        nm.names, nm.components, nm.extensions, nm.timed, true, true, nm.formulas, false
    )
end

"""
$(TYPEDSIGNATURES)

The name of the argument `key` (`:state`, `:control`, `:variable`, the key of an extension
argument) or of the time (`:time`, `:initial_time`, `:final_time`); `string(key)` when
unknown.
"""
argument_name(nm::DisplayNames, key::Symbol) = get(nm.names, key, string(key))

"""
$(TYPEDSIGNATURES)

The names of the components of the argument `key`; empty when unknown.
"""
component_names(nm::DisplayNames, key::Symbol) = get(nm.components, key, String[])

"""
$(TYPEDSIGNATURES)

The arguments of the path shape written with the names of the problem, for instance
`t, x(t), u(t), v`; the time only when the problem is not autonomous, the control and the
variable only when the problem has them, the extension arguments last.
"""
function path_arguments(nm::DisplayNames)
    t = argument_name(nm, :time)
    s = is_autonomous(nm) ? "" : "$t, "
    s *= "$(argument_name(nm, :state))($t)"
    nm.has_control && (s *= ", $(argument_name(nm, :control))($t)")
    nm.has_variable && (s *= ", $(argument_name(nm, :variable))")
    for (e, timed) in nm.extensions   # extension arguments come last (spec § Callback conventions)
        s *= timed ? ", $e($t)" : ", $e"
    end
    return s
end

"""
$(TYPEDSIGNATURES)

The arguments of the endpoint shape written with the names of the problem, for instance
`x(t0), x(tf), v`.
"""
function endpoint_arguments(nm::DisplayNames)
    x = argument_name(nm, :state)
    s = "$x($(argument_name(nm, :initial_time))), $x($(argument_name(nm, :final_time)))"
    nm.has_variable && (s *= ", $(argument_name(nm, :variable))")
    for (e, _) in nm.extensions   # values at the end points: no time
        s *= ", $e"
    end
    return s
end

"""
    shape_arguments(shape, names)

The arguments of a callback shape written with the names of the problem. A new shape adds
a method; the fallback is `…`.
"""
shape_arguments(::AbstractShape, nm) = "…"
shape_arguments(::PathShape, nm::DisplayNames) = path_arguments(nm)
shape_arguments(::EndpointShape, nm::DisplayNames) = endpoint_arguments(nm)

number_text(x::Real) = isinf(x) ? (x > 0 ? "∞" : "-∞") : string(x)
number_text(x::AbstractFloat) = isinf(x) ? (x > 0 ? "∞" : "-∞") : string(Float64(x))
function number_text(v::AbstractVector)
    return length(v) == 1 ? number_text(v[1]) : "[" * join(number_text.(v), ", ") * "]"
end

# a formula that is a relation, or binds less, needs parentheses between its bounds (a
# condition `a ? b : c` has them already, see `Syntax.text`)
function _side_text(s::AbstractString)
    e = Meta.parse(s; raise=false)
    loose =
        e isa Expr && (
            e.head in (:comparison, :&&, :||, :->, :(=)) ||
            (e.head === :call && e.args[1] isa Symbol && _binds_less(e.args[1]))
        )
    return loose ? "($s)" : s
end
function _binds_less(op::Symbol)
    p = Base.operator_precedence(op)
    return 0 < p ≤ Base.operator_precedence(:≤)
end

function bounds_text(lb, ub, formula)
    expr = _side_text(formula)
    lb == ub && return "$expr = $(number_text(lb))"
    lo = all(isinf, lb) ? "" : "$(number_text(lb)) ≤ "
    hi = all(isinf, ub) ? "" : " ≤ $(number_text(ub))"
    return lo * expr * hi
end

# not specialised on the value of `what`: `juliac --trim=safe` refuses such a call
Base.@constprop :none @noinline count_text(k, what) = k == 1 ? "1 $what" : "$k $(what)s"

rows_text(r) = length(r) == 1 ? string(first(r)) : string(r)

_labels(ls) = join(":" .* string.(ls), ", ")

# ---------------------------------------------------------------------------------------
# show_math
# ---------------------------------------------------------------------------------------

"""
    show_math(io, kind, block, names)

Display of a block of constraints of this kind, one line per row or label, each starting
with `"\n      "`; `names` is a `DisplayNames`. A new kind adds a method; the fallback
prints the name of the block type. `show_math(io, kind, block)` uses `default_names()`.
"""
function show_math(io::IO, kind, block, nm)
    print(io, "\n      ", nameof(typeof(block)))
    return nothing
end
show_math(io::IO, kind, block) = show_math(io, kind, block, default_names())

function show_math(io::IO, kind::AbstractBoxKind, block::BoxBlock, nm::DisplayNames)
    what = box_argument(kind)
    comps = component_names(nm, what)
    base = argument_name(nm, what)
    timed = get(nm.timed, what, what !== :variable)
    t = argument_name(nm, :time)
    labels, idx = row_labels(block), component_indices(block)
    lb, ub = lower_bounds(block), upper_bounds(block)
    rws = [(i, _labels(labels[i])) for i in eachindex(idx)]
    w = maximum(length(last(r)) for r in rws; init=0)
    for (i, labs) in rws
        c = idx[i]
        # without the names of the problem: the default component names (spec § Names)
        cn = c ≤ length(comps) ? comps[c] : string(base, Arguments.subscript(c))
        expr = timed ? "$cn($t)" : cn
        print(io, "\n      ", rpad(labs, w), "  ", bounds_text(lb[i:i], ub[i:i], expr))
    end
    return nothing
end

function_name(::PathConstraint) = "c"
function_name(::BoundaryConstraint) = "b"
function_name(k::AbstractNonlinearKind) = string(kind_symbol(k))

function show_math(
    io::IO, kind::AbstractNonlinearKind, block::NonlinearBlock, nm::DisplayNames
)
    args = shape_arguments(signature(kind), nm)
    # one line per label, in row order
    labels = Symbol[]
    lb, ub = lower_bounds(block), upper_bounds(block)
    for ls in row_labels(block), l in ls
        l in labels || push!(labels, l)
    end
    w = maximum(length(":" * string(l)) for l in labels; init=0)
    for l in labels
        r = rows(block, l)
        # the rows of the label in the stacked function of the block
        rr = length(r) == 1 ? string(first(r)) : "$(first(r)):$(last(r))"
        expr = if haskey(nm.formulas, (:constraint, l))
            nm.formulas[(:constraint, l)]
        elseif dimension(block) == 1
            "$(function_name(kind))($args)"
        else
            "$(function_name(kind))($args)[$rr]"
        end
        print(
            io, "\n      ", rpad(":" * string(l), w), "  ", bounds_text(lb[r], ub[r], expr)
        )
    end
    return nothing
end

# ---------------------------------------------------------------------------------------
# Pieces
# ---------------------------------------------------------------------------------------

const _SUPERSCRIPTS = ('⁰', '¹', '²', '³', '⁴', '⁵', '⁶', '⁷', '⁸', '⁹')
superscript(k::Integer) = join(_SUPERSCRIPTS[d + 1] for d in reverse(digits(k)))

# whether the components have names to show: not the case of a scalar named as its argument
_has_own_names(a) = !(dimension(a) == 1 && components(a)[1] == name(a))

function argument_line(io, label, a::Union{Nothing,AbstractArgument}, timed, t)
    isnothing(a) && return nothing
    n = dimension(a)
    space = n == 1 ? "R" : "R" * superscript(n)
    print(
        io,
        "\n  ",
        rpad(label, max(11, length(label) + 1)),
        name(a),
        timed ? "($t)" : "",
        " ∈ ",
        space,
    )
    _has_own_names(a) && print(io, ", components ", join(components(a), ", "))
    return nothing
end

function _extension_lines(io, extensions, t)
    for (k, a) in pairs(extensions)
        argument_line(io, string(k), a, is_time_dependent(a), t)
    end
    return nothing
end

_time_text(p::FixedTime, v) = number_text(p.value)
function _time_text(p::FreeTime, v)
    return if isnothing(v) || p.index > dimension(v)
        "free (index $(p.index))"
    else
        "$(components(v)[p.index]) (free)"
    end
end

function _times_line(io, times, time, variable)
    isnothing(times) && return nothing
    t = name(time)
    p0, pf = initial_point(times), final_point(times)
    print(
        io,
        "\n  ",
        rpad("time", 11),
        t,
        " ∈ [",
        name(p0),
        ", ",
        name(pf),
        "], ",
        name(p0),
        " = ",
        _time_text(p0, variable),
        ", ",
        name(pf),
        " = ",
        _time_text(pf, variable),
    )
    for p in interior_points(times)
        print(io, ", ", name(p), " = ", _time_text(p, variable))
    end
    return nothing
end

"""
    term_text(term, names)

Text of a cost term in the display of a model; `names` is a `DisplayNames`. A new term
type adds a method; the fallback is the name of the type.
"""
term_text(term, nm) = string(nameof(typeof(term)))
function term_text(term::MayerTerm, nm::DisplayNames)
    x = "$(argument_name(nm, :state))($(argument_name(nm, :final_time)))"
    known = callback_text(term.g, x)
    isnothing(known) || return known
    return get(() -> "g($(endpoint_arguments(nm)))", nm.formulas, :mayer)
end
function term_text(term::LagrangeTerm, nm::DisplayNames)
    t = argument_name(nm, :time)
    f0 = callback_text(term.f0, "$(argument_name(nm, :state))($t)")
    if isnothing(f0)
        f0 = get(() -> "f⁰($(path_arguments(nm)))", nm.formulas, :lagrange)
    end
    return "∫ $f0 d$t"
end
"""
    callback_text(f, x)

Text of a function of a cost that says by itself what it computes, `x` being the text of the
state; `nothing` for a function of the user.
"""
callback_text(f, x) = nothing

"""
    declaration_text(d)
    declaration_text(d, names)

Short text of a constraint declaration in the display of a pre-model (what it constrains
and its bounds). A new declaration type adds a method; the fallback is the name of the
type. With `names`, the `DisplayNames` of the pre-model, the text can contain them; by default,
it is the text without names.
"""
declaration_text(d, nm::DisplayNames) = declaration_text(d)
declaration_text(d) = string(nameof(typeof(d)))
function declaration_text(d::BoxDeclaration)
    what = isnothing(d.rg) ? "all components" : "components $(d.rg)"
    return what * ", " * bounds_text(d.lb, d.ub, "·")
end
declaration_text(d::NonlinearDeclaration) = "nonlinear, " * bounds_text(d.lb, d.ub, "·")

_declaration_text(d, formula, nm) = declaration_text(d, nm)
_declaration_text(d::NonlinearDeclaration, f::String, nm) = bounds_text(d.lb, d.ub, f)

_criterion_text(o) = criterion(o) === :min ? "minimise" : "maximise"

function _objective_line(io, o, nm)
    isnothing(o) && return nothing
    parts = String[term_text(term, nm) for term in terms(o)]
    print(io, "\n  ", rpad("objective", 11), _criterion_text(o), " ", join(parts, " + "))
    return nothing
end

"""
    dynamics_text(d, names, n)

Text of a dynamics form in the display (after `dynamics`); `names` is a `DisplayNames`
and `n` the state dimension. A new form adds a method; the fallback is the name of the
type.
"""
dynamics_text(d, nm, n) = string(nameof(typeof(d)))
function dynamics_text(::FullDynamics, nm::DisplayNames, n)
    f = get(() -> "f($(path_arguments(nm)))", nm.formulas, (:dynamics,))
    return "d$(argument_name(nm, :state))/d$(argument_name(nm, :time)) = $f"
end
function dynamics_text(d::PartialDynamics, nm::DisplayNames, n)
    any(p -> haskey(nm.formulas, (:dynamics, first(p))), d.parts) &&
        return _dynamics_formulas(d, nm, n)
    s = dynamics_text(FullDynamics(nothing), nm, n)
    rs = sort(first.(d.parts); by=first)
    s *= ", given on rows " * join(map(rows_text, rs), ", ")
    missing_rows = setdiff(1:n, (i for r in rs for i in r))
    isempty(missing_rows) || (s *= "; rows " * join(missing_rows, ", ") * " missing")
    return s
end

# one line per piece, with its formula when it is known
function _dynamics_formulas(d::PartialDynamics, nm::DisplayNames, n)
    x, t = argument_name(nm, :state), argument_name(nm, :time)
    comps = component_names(nm, :state)
    lines = map(sort(d.parts; by=p -> first(first(p)))) do (r, _)
        left = length(r) == 1 && r[1] ≤ length(comps) ? comps[r[1]] : "$x[$(rows_text(r))]"
        f = get(() -> "f($(path_arguments(nm)))", nm.formulas, (:dynamics, r))
        return "d$left/d$t = $f"
    end
    missing_rows = setdiff(1:n, (i for p in d.parts for i in first(p)))
    isempty(missing_rows) || push!(lines, "rows $(join(missing_rows, ", ")) missing")
    return join(lines, "\n" * " "^13)
end

function _dynamics_line(io, d, nm, n)
    isnothing(d) && return nothing
    print(io, "\n  ", rpad("dynamics", 11), dynamics_text(d, nm, n))
    return nothing
end

"""
    definition_text(d)

Text of a definition in the display (after `definition`), or `nothing` for no line. A new
definition type adds a method; the fallback is the name of the type.
"""
definition_text(d) = string(nameof(typeof(d)))
definition_text(::EmptyDefinition) = nothing
definition_text(::StatementDefinition) = nothing      # its formulas are in the other lines

function _definition_line(io, d)
    s = definition_text(d)
    isnothing(s) || print(io, "\n  ", rpad("definition", 11), s)
    return nothing
end

_td(::Nothing) = "time dependence not declared"
_td(::Type{Autonomous}) = "autonomous"
_td(::Type{NonAutonomous}) = "non-autonomous"

# ---------------------------------------------------------------------------------------
# show
# ---------------------------------------------------------------------------------------

"The first words of the display of a model."
title(::AbstractModel) = "Optimal control problem"
"The dynamics of a model, as it is displayed."
shown_dynamics(ocp::AbstractModel) = ocp.dynamics_declaration
"The setters missing in a pre-model with this state, other than those of every problem."
missing_setters(state, pre::PreModel) = String[]
"""
The lines, as `label => text`, that a state of this type adds after the arguments in the
display of a model or of a pre-model.
"""
state_lines(state, p, nm::DisplayNames) = Pair{String,String}[]
function _state_lines(io, p, nm)
    for (label, text) in state_lines(p.state, p, nm)
        print(io, "\n  ", rpad(label, 11), text)
    end
    return nothing
end

function Base.show(io::IO, ::MIME"text/plain", ocp::AbstractModel)
    nm = _names(ocp)
    t = argument_name(nm, :time)
    print(
        io,
        title(ocp),
        " (",
        _td(time_dependence(ocp)),
        has_control(ocp) ? "" : ", control-free",
        ")",
    )
    _times_line(io, ocp.times, ocp.time, ocp.variable)
    argument_line(io, "state", ocp.state, true, t)
    argument_line(io, "control", ocp.control, true, t)
    argument_line(io, "variable", ocp.variable, false, t)
    _extension_lines(io, ocp.extensions, t)
    _state_lines(io, ocp, nm)
    _objective_line(io, ocp.objective, nm)
    _dynamics_line(io, shown_dynamics(ocp), nm, state_dimension(ocp))
    if !isempty(ocp.constraints)
        print(io, "\n  constraints")
        for (k, blk) in pairs(ocp.constraints)
            print(io, "\n    ", k, " (", count_text(dimension(blk), "row"), ")")
            show_math(io, block_kind(blk), blk, nm)
        end
    end
    _definition_line(io, ocp.definition)
    return nothing
end

function Base.show(io::IO, ocp::AbstractModel)
    print(
        io,
        nameof(typeof(ocp)),
        "(n = ",
        state_dimension(ocp),
        ", m = ",
        control_dimension(ocp),
        ", q = ",
        variable_dimension(ocp),
        ", ",
        count_text(length(ocp.constraint_declarations), "constraint"),
        ")",
    )
    return nothing
end

function Base.show(io::IO, ::MIME"text/plain", pre::PreModel)
    nm = _names(pre)
    t = argument_name(nm, :time)
    print(io, "Pre-model of an optimal control problem (", _td(time_dependence(pre)), ")")
    _times_line(io, pre.times, pre.time, pre.variable)
    argument_line(io, "state", pre.state, true, t)
    argument_line(io, "control", pre.control, true, t)
    argument_line(io, "variable", pre.variable, false, t)
    _extension_lines(io, pre.extensions, t)
    _state_lines(io, pre, nm)
    _objective_line(io, pre.objective, nm)
    st = pre.state
    _dynamics_line(io, pre.dynamics, nm, isnothing(st) ? 0 : dimension(st))
    if !isempty(pre.constraints)
        print(io, "\n  constraints")
        w = maximum(length(":" * string(l)) for l in keys(pre.constraints))
        for (l, d) in pre.constraints
            print(
                io,
                "\n    ",
                rpad(":" * string(l), w),
                "  ",
                kind_symbol(declaration_kind(d)),
                ", ",
                _declaration_text(d, get(nm.formulas, (:constraint, l), nothing), nm),
            )
        end
    end
    _definition_line(io, definition(pre))
    has(w) =
        is_declared(pre, w) || (w === :time_dependence && !isnothing(time_dependence(pre)))
    missing_parts = String[s for (w, s) in Models._required(pre) if !has(w)]
    append!(missing_parts, missing_setters(st, pre))
    isempty(missing_parts) ||
        print(io, "\n  missing for build: ", join(missing_parts, ", "))
    return nothing
end

# Blocks and declarations, read on their own (in the REPL, or printed in a tuple). A block
# does not know the names of its problem: it is shown with the default names (`x`, `u`,
# `v`, components `x₁`, …); `show(ocp)` shows it with the names of the problem.
function Base.show(io::IO, ::MIME"text/plain", b::AbstractConstraintBlock)
    k = block_kind(b)
    print(
        io,
        "Constraints of kind :",
        kind_symbol(k),
        " (",
        count_text(dimension(b), "row"),
        ")",
    )
    show_math(io, k, b, default_names())
    return nothing
end
function Base.show(io::IO, b::AbstractConstraintBlock)
    print(
        io,
        nameof(typeof(b)),
        "(:",
        kind_symbol(block_kind(b)),
        ", ",
        count_text(dimension(b), "row"),
        ")",
    )
    return nothing
end
function Base.show(io::IO, ::MIME"text/plain", d::AbstractConstraintDeclaration)
    print(
        io,
        "Constraint of kind :",
        kind_symbol(declaration_kind(d)),
        ", ",
        declaration_text(d),
    )
    return nothing
end
function Base.show(io::IO, d::AbstractConstraintDeclaration)
    print(io, nameof(typeof(d)), "(:", kind_symbol(declaration_kind(d)), ")")
    return nothing
end

# The other parts of a problem, on one line: the default display of Julia would give the
# types of all their fields, closures included.
Base.show(io::IO, a::TimeArgument) = print(io, "TimeArgument(", name(a), ")")
function Base.show(io::IO, a::AbstractArgument)
    n = dimension(a)
    print(io, nameof(typeof(a)), "(", name(a), " ∈ R", n == 1 ? "" : superscript(n))
    _has_own_names(a) && print(io, ", components ", join(components(a), ", "))
    print(io, ")")
    return nothing
end

_point_text(p::AbstractTimePoint) = name(p)
_point_text(p::FixedTime) = "$(name(p)) = $(p.value)"     # all the digits of its type
_point_text(p::FreeTime) = "$(name(p)) = $(_time_text(p, nothing))"
function Base.show(io::IO, p::Union{FixedTime,FreeTime})
    print(io, nameof(typeof(p)), "(", _point_text(p), ")")
    return nothing
end
function Base.show(io::IO, ts::TimeRegistry)
    points = (initial_point(ts), final_point(ts), interior_points(ts)...)
    print(io, "TimeRegistry(", join(map(_point_text, points), ", "), ")")
    return nothing
end

# a trajectory: the size of its values, then what it is made of
_size_text(::AbstractTrajectory{()}) = "number"
_size_text(X::AbstractTrajectory) = string(join(value_size(X), " × "), " values")
function Base.show(io::IO, X::AbstractTrajectory)
    print(io, nameof(typeof(X)), "(", _size_text(X))
    grid = time_grid(X)
    grid === nothing || print(
        io,
        ", ",
        count_text(length(grid), "node"),
        " on [",
        first(grid),
        ", ",
        last(grid),
        "]",
    )
    print(io, ")")
    return nothing
end

function Base.show(io::IO, o::ObjectiveFunction)
    # an objective does not know the arguments of its problem: the types of its terms only
    parts = [string(nameof(typeof(term))) for term in terms(o)]
    print(io, "ObjectiveFunction(", _criterion_text(o), " ", join(parts, " + "), ")")
    return nothing
end
Base.show(io::IO, term::Union{MayerTerm,LagrangeTerm}) = print(io, nameof(typeof(term)))

Base.show(io::IO, ::FullDynamics) = print(io, "FullDynamics")
function Base.show(io::IO, d::PartialDynamics)
    print(io, "PartialDynamics(rows ", join(map(rows_text ∘ first, d.parts), ", "), ")")
    return nothing
end

function Base.show(io::IO, s::Stacked)
    print(io, "Stacked(", count_text(length(s.fs), "function"))
    isempty(s.ranges) || print(io, ", rows ", join(map(rows_text, s.ranges), ", "))
    print(io, ")")
    return nothing
end

# subtypes of `Function`, whose `text/plain` display has a method of its own
const _ConstraintFunction = Union{Models._Value,Models._Components}
function Base.show(io::IO, ::Models._Value{D}) where {D}
    print(io, "constraint function (", count_text(D, "row"), ")")
    return nothing
end
function Base.show(io::IO, c::Models._Components)
    print(
        io,
        "constraint function (components ",
        rows_text(c.indices),
        " of argument ",
        c.position,
        ")",
    )
    return nothing
end
Base.show(io::IO, ::MIME"text/plain", c::_ConstraintFunction) = show(io, c)

function Base.show(io::IO, pre::PreModel)
    print(io, "PreModel(", count_text(length(pre.constraints), "constraint"), ")")
    return nothing
end

# ---------------------------------------------------------------------------------------
# Solutions
# ---------------------------------------------------------------------------------------

function _trajectory_text(X)
    g, I = time_grid(X), Trajectories.interpolation(X)
    (isnothing(g) || isnothing(I)) && return "a function of the time"
    return "sampled on $(length(g)) points, " * lowercase(string(nameof(typeof(I))))
end

function Base.show(io::IO, ::MIME"text/plain", sol::AbstractSolution)
    ocp = model(sol)
    line(label, text) = print(io, "\n  ", rpad(label, max(11, length(label) + 1)), text)
    print(
        io,
        nameof(typeof(sol)),
        " (status :",
        status(sol),
        successful(sol) ? ", successful)" : ", not successful)",
    )
    t = time_name(sol)
    line("time", "$t ∈ [$(initial_time(sol)), $(final_time(sol))]")
    # the state and the control as in the display of the model (domains add methods)
    argument_line(io, "state", ocp.state, true, t)
    print(io, ", ", _trajectory_text(state(sol)))
    if control(sol) !== nothing
        argument_line(io, "control", ocp.control, true, t)
        print(io, ", ", _trajectory_text(control(sol)))
    end
    variable(sol) === nothing ||
        line("variable", "$(variable_name(sol)) = $(variable(sol))")
    line("objective", "$(objective(sol)) ($(criterion(sol)))")
    p = costate(sol)
    line(
        "costate",
        if p === nothing
            "not given"
        else
            _trajectory_text(p) * ", p⁰ = $(costate_normalisation(sol))"
        end,
    )
    kinds = [k for k in constraint_kinds(ocp) if has_multipliers(sol, k)]
    isempty(constraint_kinds(ocp)) || line(
        "multipliers", isempty(kinds) ? "not given" : join((":$k" for k in kinds), ", ")
    )
    iterations(sol) === nothing || line("iterations", string(iterations(sol)))
    v = constraints_violation(sol)
    v === nothing || line("violation", "$v (reported)")
    isempty(message(sol)) || line("message", repr(message(sol)))
    return nothing
end

end # module
