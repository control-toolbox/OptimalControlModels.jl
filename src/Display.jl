"""
Text display of pre-models and models, in mathematical form.
"""
module Display

using DocStringExtensions
using Compat: @compat
using ..Basics
using ..Arguments
using ..Times
using ..Dynamics
using ..Objective
using ..PreModels
using ..Constraints
import ..Constraints: show_math
using ..Models

@compat public term_text, declaration_text

# ---------------------------------------------------------------------------------------
# Names used in formulas, passed to `show_math` through the IOContext key `:ocm_names`
# ---------------------------------------------------------------------------------------

_nm(a, default) = isnothing(a) ? default : name(a)
_cs(a) = isnothing(a) ? String[] : components(a)

function _names(time, times, state, control, variable, extensions=nothing)
    ext = isnothing(extensions) ? Pair{Symbol,AbstractArgument}[] : collect(extensions)
    return (
        t=_nm(time, "t"),
        t0=isnothing(times) ? "t0" : name(initial_point(times)),
        tf=isnothing(times) ? "tf" : name(final_point(times)),
        x=_nm(state, "x"),
        u=_nm(control, "u"),
        v=_nm(variable, "v"),
        components=Dict{Symbol,Vector{String}}(
            :state => _cs(state), :control => _cs(control), :variable => _cs(variable),
            (k => components(a) for (k, a) in ext)...,
        ),
        arg_names=Dict{Symbol,String}(:state => _nm(state, "x"), :control => _nm(control, "u"),
            :variable => _nm(variable, "v"), (k => name(a) for (k, a) in ext)...),
        extensions=String[name(a) for (_, a) in ext],
    )
end
_names(pre::PreModel) = _names(pre.time, pre.times, pre.state, pre.control, pre.variable, pre.extensions)
_names(ocp::Model) = _names(ocp.time, ocp.times, ocp.state, ocp.control, ocp.variable, ocp.extensions)

_default_names() = _names(nothing, nothing, nothing, nothing, nothing)

# argument lists of the callback shapes, written with the names of the problem
function _path_args(nm, has_u, has_v)
    s = "$(nm.t), $(nm.x)($(nm.t))"
    has_u && (s *= ", $(nm.u)($(nm.t))")
    has_v && (s *= ", $(nm.v)")
    for e in nm.extensions   # extension arguments come last (spec § Callback conventions)
        s *= ", $e"
    end
    return s
end
function _endpoint_args(nm, has_v)
    s = "$(nm.x)($(nm.t0)), $(nm.x)($(nm.tf))"
    has_v && (s *= ", $(nm.v)")
    for e in nm.extensions
        s *= ", $e"
    end
    return s
end

_fmt(x::Real) = isinf(x) ? (x > 0 ? "∞" : "-∞") : string(x)
_fmt(x::AbstractFloat) = isinf(x) ? (x > 0 ? "∞" : "-∞") : string(Float64(x))
_fmt(v::AbstractVector) = length(v) == 1 ? _fmt(v[1]) : "[" * join(_fmt.(v), ", ") * "]"

function _bounds_text(lb, ub, expr)
    lb == ub && return "$expr = $(_fmt(lb))"
    lo = all(isinf, lb) ? "" : "$(_fmt(lb)) ≤ "
    hi = all(isinf, ub) ? "" : " ≤ $(_fmt(ub))"
    return lo * expr * hi
end

_count(k, what) = k == 1 ? "1 $what" : "$k $(what)s"

_labels(ls) = join(":" .* string.(ls), ", ")

# ---------------------------------------------------------------------------------------
# show_math for the five kinds
# ---------------------------------------------------------------------------------------

function show_math(io::IO, kind::AbstractBoxKind, block::BoxBlock)
    nm = get(io, :ocm_names, _default_names())
    what = box_argument(kind)
    comps = get(nm.components, what, String[])
    base = get(nm.arg_names, what, string(what))
    timed = what !== :variable
    rows = [(i, _labels(block.labels[i])) for i in eachindex(block.indices)]
    w = maximum(length(last(r)) for r in rows; init=0)
    for (i, labs) in rows
        c = block.indices[i]
        cn = c ≤ length(comps) ? comps[c] : "$base[$c]"
        expr = timed ? "$cn($(nm.t))" : cn
        print(io, "\n      ", rpad(labs, w), "  ", _bounds_text(block.lb[i:i], block.ub[i:i], expr))
    end
    return nothing
end

_function_name(::PathConstraint) = "c"
_function_name(::BoundaryConstraint) = "b"
_function_name(k::AbstractNonlinearKind) = string(kind_symbol(k))

function show_math(io::IO, kind::AbstractNonlinearKind, block::NonlinearBlock)
    nm = get(io, :ocm_names, _default_names())
    has_u = get(io, :ocm_has_control, true)
    has_v = get(io, :ocm_has_variable, true)
    args = signature(kind) isa EndpointShape ? _endpoint_args(nm, has_v) : _path_args(nm, has_u, has_v)
    # one line per label, in row order
    labels = Symbol[]
    for ls in block.labels, l in ls
        l in labels || push!(labels, l)
    end
    w = maximum(length(":" * string(l)) for l in labels; init=0)
    for l in labels
        r = block.rows[l]
        # the rows of the label in the stacked function of the block
        rows = length(r) == 1 ? string(first(r)) : "$(first(r)):$(last(r))"
        expr = dimension(block) == 1 ? "$(_function_name(kind))($args)" : "$(_function_name(kind))($args)[$rows]"
        print(io, "\n      ", rpad(":" * string(l), w), "  ", _bounds_text(block.lb[r], block.ub[r], expr))
    end
    return nothing
end

# ---------------------------------------------------------------------------------------
# Pieces
# ---------------------------------------------------------------------------------------

const _SUPERSCRIPTS = ('⁰', '¹', '²', '³', '⁴', '⁵', '⁶', '⁷', '⁸', '⁹')
_superscript(k::Integer) = join(_SUPERSCRIPTS[d + 1] for d in reverse(digits(k)))

function _argument_line(io, label, a::Union{Nothing,AbstractArgument}, timed, t)
    isnothing(a) && return nothing
    n = dimension(a)
    space = n == 1 ? "R" : "R" * _superscript(n)
    print(io, "\n  ", rpad(label, 11), name(a), timed ? "($t)" : "", " ∈ ", space)
    cs = components(a)
    if !(n == 1 && cs[1] == name(a))
        print(io, ", components ", join(cs, ", "))
    end
    return nothing
end

_time_text(p::FixedTime, v) = _fmt(p.value)
_time_text(p::FreeTime, v) = isnothing(v) || p.index > dimension(v) ? "free (index $(p.index))" : "$(components(v)[p.index]) (free)"

function _times_line(io, times, time, variable)
    isnothing(times) && return nothing
    t = name(time)
    p0, pf = initial_point(times), final_point(times)
    print(io, "\n  ", rpad("time", 11), t, " ∈ [", name(p0), ", ", name(pf), "], ",
        name(p0), " = ", _time_text(p0, variable), ", ", name(pf), " = ", _time_text(pf, variable))
    for p in interior_points(times)
        print(io, ", ", name(p), " = ", _time_text(p, variable))
    end
    return nothing
end

"""
    term_text(term, nm, has_u, has_v)

Text of a cost term in the display of a model. A new term type adds a method; the
fallback is the name of the type.
"""
term_text(term, nm, has_u, has_v) = string(nameof(typeof(term)))
term_text(::MayerTerm, nm, has_u, has_v) = "g($(_endpoint_args(nm, has_v)))"
term_text(::LagrangeTerm, nm, has_u, has_v) = "∫ f⁰($(_path_args(nm, has_u, has_v))) d$(nm.t)"

"""
    declaration_text(d)

Short text of a constraint declaration in the display of a pre-model (what it constrains
and its bounds). A new declaration type adds a method; the fallback is the name of the
type.
"""
declaration_text(d) = string(nameof(typeof(d)))
function declaration_text(d::BoxDeclaration)
    what = isnothing(d.rg) ? "all components" : "components $(d.rg)"
    return what * ", " * _bounds_text(d.lb, d.ub, "·")
end
declaration_text(d::NonlinearDeclaration) = "nonlinear, " * _bounds_text(d.lb, d.ub, "·")

function _objective_line(io, o, nm, has_u, has_v)
    isnothing(o) && return nothing
    parts = String[term_text(term, nm, has_u, has_v) for term in terms(o)]
    print(io, "\n  ", rpad("objective", 11), criterion(o) === :min ? "minimise " : "maximise ", join(parts, " + "))
    return nothing
end

function _dynamics_line(io, d, nm, has_u, has_v, n)
    isnothing(d) && return nothing
    print(io, "\n  ", rpad("dynamics", 11), "d$(nm.x)/d$(nm.t) = f($(_path_args(nm, has_u, has_v)))")
    if d isa PartialDynamics
        rs = sort(first.(d.parts); by=first)
        print(io, ", given on rows ", join((length(r) == 1 ? string(first(r)) : string(r) for r in rs), ", "))
        missing_rows = setdiff(1:n, (i for r in rs for i in r))
        isempty(missing_rows) || print(io, "; rows ", join(missing_rows, ", "), " missing")
    end
    return nothing
end

function _definition_line(io, d)
    d isa EmptyDefinition && return nothing
    print(io, "\n  ", rpad("definition", 11))
    if d isa ExpressionDefinition
        print(io, "expression")
        for l in split(string(Base.remove_linenums!(deepcopy(d.expr))), '\n')
            print(io, "\n      ", l)
        end
    else
        print(io, typeof(d))
    end
    return nothing
end

_td(::Nothing) = "time dependence not declared"
_td(::Autonomous) = "autonomous"
_td(::NonAutonomous) = "non-autonomous"

# ---------------------------------------------------------------------------------------
# show
# ---------------------------------------------------------------------------------------

function Base.show(io::IO, ::MIME"text/plain", ocp::Model)
    nm = _names(ocp)
    hu, hv = has_control(ocp), has_variable(ocp)
    print(io, "Optimal control problem (", _td(time_dependence(ocp)), hu ? "" : ", control-free", ")")
    _times_line(io, ocp.times, ocp.time, ocp.variable)
    _argument_line(io, "state", ocp.state, true, nm.t)
    _argument_line(io, "control", ocp.control, true, nm.t)
    _argument_line(io, "variable", ocp.variable, false, nm.t)
    _objective_line(io, ocp.objective, nm, hu, hv)
    _dynamics_line(io, ocp.dynamics_declaration, nm, hu, hv, state_dimension(ocp))
    if !isempty(ocp.constraints)
        print(io, "\n  constraints")
        ctx = IOContext(io, :ocm_names => nm, :ocm_has_control => hu, :ocm_has_variable => hv)
        for (k, blk) in pairs(ocp.constraints)
            print(io, "\n    ", k, " (", _count(dimension(blk), "row"), ")")
            show_math(ctx, blk.kind, blk)
        end
    end
    _definition_line(io, ocp.definition)
    return nothing
end

function Base.show(io::IO, ocp::Model)
    print(io, "Model(n = ", state_dimension(ocp), ", m = ", control_dimension(ocp), ", q = ",
        variable_dimension(ocp), ", ", _count(length(ocp.constraint_declarations), "constraint"), ")")
    return nothing
end

function Base.show(io::IO, ::MIME"text/plain", pre::PreModel)
    nm = _names(pre)
    hu, hv = !isnothing(pre.control), !isnothing(pre.variable)
    print(io, "Pre-model of an optimal control problem (", _td(pre.time_dependence), ")")
    _times_line(io, pre.times, pre.time, pre.variable)
    _argument_line(io, "state", pre.state, true, nm.t)
    _argument_line(io, "control", pre.control, true, nm.t)
    _argument_line(io, "variable", pre.variable, false, nm.t)
    _objective_line(io, pre.objective, nm, hu, hv)
    st = pre.state
    _dynamics_line(io, pre.dynamics, nm, hu, hv, isnothing(st) ? 0 : dimension(st))
    if !isempty(pre.constraints)
        print(io, "\n  constraints")
        w = maximum(length(":" * string(l)) for l in keys(pre.constraints))
        for (l, d) in pre.constraints
            print(io, "\n    ", rpad(":" * string(l), w), "  ", kind_symbol(declaration_kind(d)), ", ",
                declaration_text(d))
        end
    end
    _definition_line(io, pre.definition)
    missing_parts = [s for (w, s) in Models._REQUIRED if !is_declared(pre, w)]
    isempty(missing_parts) || print(io, "\n  missing for build: ", join(missing_parts, ", "))
    return nothing
end

function Base.show(io::IO, pre::PreModel)
    print(io, "PreModel(", _count(length(pre.constraints), "constraint"), ")")
    return nothing
end

end # module
