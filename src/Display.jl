"""
Text display of pre-models and models, in mathematical form.
"""
module Display

using DocStringExtensions
using ..Basics
using ..Arguments
using ..Times
using ..Dynamics
using ..Objective
using ..PreModels
using ..Constraints
import ..Constraints: show_math
using ..Models

# ---------------------------------------------------------------------------------------
# Names used in formulas, passed to `show_math` through the IOContext key `:ocm_names`
# ---------------------------------------------------------------------------------------

_nm(a, default) = isnothing(a) ? default : name(a)
_cs(a) = isnothing(a) ? String[] : components(a)

function _names(time, times, state, control, variable)
    return (
        t=_nm(time, "t"),
        t0=isnothing(times) ? "t0" : name(initial_point(times)),
        tf=isnothing(times) ? "tf" : name(final_point(times)),
        x=_nm(state, "x"),
        u=_nm(control, "u"),
        v=_nm(variable, "v"),
        components=Dict(:state => _cs(state), :control => _cs(control), :variable => _cs(variable)),
    )
end
_names(pre::PreModel) = _names(pre.time, pre.times, pre.state, pre.control, pre.variable)
_names(ocp::Model) = _names(ocp.time, ocp.times, ocp.state, ocp.control, ocp.variable)

_default_names() = _names(nothing, nothing, nothing, nothing, nothing)

# argument lists of the callback shapes, written with the names of the problem
function _path_args(nm, has_u, has_v)
    s = "$(nm.t), $(nm.x)($(nm.t))"
    has_u && (s *= ", $(nm.u)($(nm.t))")
    has_v && (s *= ", $(nm.v)")
    return s
end
function _endpoint_args(nm, has_v)
    s = "$(nm.x)($(nm.t0)), $(nm.x)($(nm.tf))"
    has_v && (s *= ", $(nm.v)")
    return s
end

_fmt(x::Real) = isinf(x) ? (x > 0 ? "∞" : "-∞") : repr(x)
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
    comps = nm.components[what]
    timed = what !== :variable
    rows = [(i, _labels(block.labels[i])) for i in eachindex(block.indices)]
    w = maximum(length(last(r)) for r in rows; init=0)
    for (i, labs) in rows
        c = block.indices[i]
        cn = c ≤ length(comps) ? comps[c] : "$(getfield(nm, what === :state ? :x : what === :control ? :u : :v))[$c]"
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
        expr = length(r) == 1 ? "$(_function_name(kind))($args)" : "$(_function_name(kind))($args)[$(length(r))]"
        print(io, "\n      ", rpad(":" * string(l), w), "  ", _bounds_text(block.lb[r], block.ub[r], expr))
    end
    return nothing
end

# ---------------------------------------------------------------------------------------
# Pieces
# ---------------------------------------------------------------------------------------

const _SUPERSCRIPTS = ('⁰', '¹', '²', '³', '⁴', '⁵', '⁶', '⁷', '⁸', '⁹')
_superscript(k::Integer) = join(_SUPERSCRIPTS[d + 1] for d in reverse(digits(k)))

function _argument_line(io, label, a, timed, t)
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

function _objective_line(io, o, nm, has_u, has_v)
    isnothing(o) && return nothing
    parts = String[]
    has_term(o, MayerTerm) && push!(parts, "g($(_endpoint_args(nm, has_v)))")
    has_term(o, LagrangeTerm) && push!(parts, "∫ f⁰($(_path_args(nm, has_u, has_v))) d$(nm.t)")
    print(io, "\n  ", rpad("objective", 11), criterion(o) === :min ? "minimise " : "maximise ", join(parts, " + "))
    return nothing
end

function _dynamics_line(io, d, nm, has_u, has_v, n)
    isnothing(d) && return nothing
    print(io, "\n  ", rpad("dynamics", 11), "d$(nm.x)/d$(nm.t) = f($(_path_args(nm, has_u, has_v)))")
    if d isa PartialDynamics
        rs = sort(first.(d.parts); by=first)
        print(io, ", given on rows ", join((length(r) == 1 ? string(first(r)) : string(r) for r in rs), ", "))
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
    _dynamics_line(io, pre.dynamics, nm, hu, hv, isnothing(pre.state) ? 0 : dimension(pre.state))
    if !isempty(pre.constraints)
        print(io, "\n  constraints")
        w = maximum(length(":" * string(l)) for l in keys(pre.constraints))
        for (l, d) in pre.constraints
            k = d.kind
            what = d isa BoxDeclaration ? (isnothing(d.rg) ? "all components" : "components $(d.rg)") : "nonlinear"
            print(io, "\n    ", rpad(":" * string(l), w), "  ", kind_symbol(k), ", ", what, ", ",
                _bounds_text(d.lb, d.ub, "·"))
        end
    end
    _definition_line(io, pre.definition)
    missing_parts = [s for (w, s) in (
        (:time, "time!"), (:state, "state!"), (:dynamics, "dynamics!"),
        (:objective, "objective!"), (:time_dependence, "time_dependence!"),
    ) if !is_declared(pre, w)]
    isempty(missing_parts) || print(io, "\n  missing for build: ", join(missing_parts, ", "))
    return nothing
end

function Base.show(io::IO, pre::PreModel)
    print(io, "PreModel(", _count(length(pre.constraints), "constraint"), ")")
    return nothing
end

end # module
