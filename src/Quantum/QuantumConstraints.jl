"""
Constraints of the quantum problems: on the control and the variable without the state
(`:input`, `:static`), and on the state at one time point (`:point`).
"""
module QuantumConstraints

using DocStringExtensions: TYPEDEF, TYPEDFIELDS, TYPEDSIGNATURES
using LinearAlgebra: UniformScaling
using ..Basics
using ..Basics: map_callback
using ..Basics: Basics, map_functions
using ..Arguments
using ..Times
using ..Schrodinger
using ..Schrodinger: _size_text, check_reachable, identity_target
using ..Functionals
using ..PreModels
using ..Editing: Editing
using ..Constraints
using ..Constraints: bounds_eltype, function_bounds, checked_range
using ..Constraints:
    Constraints,
    accepted_keywords,
    assemble,
    block_function,
    constraint_kind,
    declaration_keywords,
    declare,
    empty_block,
    kind_issues,
    kind_symbol,
    signature,
    updated_keywords

export InputConstraint, StaticConstraint, PointConstraint
export InputShape, StaticShape, PointShape
export PointDeclaration, PointBlock, StateEntries

"Nonlinear constraints on the control and the variable, `:input`, for all times."
struct InputConstraint <: AbstractNonlinearKind end
"Nonlinear constraints on the variable, `:static`."
struct StaticConstraint <: AbstractNonlinearKind end
"Constraints on the state at one time point, `:point`."
struct PointConstraint <: AbstractConstraintKind end

"Shape `(t, u, v)`."
struct InputShape <: AbstractShape end
"Shape `(v,)`."
struct StaticShape <: AbstractShape end
"Shape `(q, v)`, with the state at one time point."
struct PointShape <: AbstractShape end

Constraints.constraint_kind(::Val{:input}) = InputConstraint()
Constraints.constraint_kind(::Val{:static}) = StaticConstraint()
Constraints.constraint_kind(::Val{:point}) = PointConstraint()
Constraints.kind_symbol(::InputConstraint) = :input
Constraints.kind_symbol(::StaticConstraint) = :static
Constraints.kind_symbol(::PointConstraint) = :point
Constraints.signature(::InputConstraint) = InputShape()
Constraints.signature(::StaticConstraint) = StaticShape()
Constraints.signature(::PointConstraint) = PointShape()
# in a solution: functions of the time for the input constraints, vectors otherwise
Constraints.multiplier_shape(::InputConstraint) = PathShape()
Constraints.multiplier_shape(::StaticConstraint) = EndpointShape()
Constraints.multiplier_shape(::PointConstraint) = EndpointShape()
function Constraints.accepted_keywords(::PointConstraint)
    return (:time, :f, :lb, :ub, :codim_f, :rg, :equals)
end

Editing.has_plain_bounds(::Union{InputConstraint,StaticConstraint}) = true

const _QuantumKind = Union{InputConstraint,StaticConstraint,PointConstraint}
const _USE_INSTEAD = "with a real state, use :path or :boundary"

# The state can be declared later, and is checked again by `build`.
function _check_state(kind, pre, context)
    pre.state isa StateArgument && throw(
        PreconditionError(
            "the state is real, and a constraint of kind :$(kind_symbol(kind)) needs a quantum state";
            suggestion=_USE_INSTEAD,
            context,
        ),
    )
    return nothing
end

function _state_issues(kind, decls, pre)
    pre.state isa StateArgument || return Issue[]
    ls = join((":$l" for (l, _) in decls), ", ")
    return [
        Issue(
            "constraints $ls of kind :$(kind_symbol(kind)) need a quantum state, and the state is real";
            suggestion="remove them ($_USE_INSTEAD), or declare the state with quantum_state!(...; replace=true)",
            context="constraints",
        ),
    ]
end

function Constraints.declare(
    kind::Union{InputConstraint,StaticConstraint}, pre::PreModel; kw...
)
    _check_state(kind, pre, "constraint!(pre, :$(kind_symbol(kind)))")
    return invoke(declare, Tuple{AbstractNonlinearKind,PreModel}, kind, pre; kw...)
end
function Constraints.kind_issues(
    kind::Union{InputConstraint,StaticConstraint},
    decls::AbstractVector{<:Pair},
    pre::PreModel,
)
    issues = _state_issues(kind, decls, pre)
    isempty(decls) || append!(issues, _argument_issues(kind, decls, pre))
    return issues
end

# a constraint on nothing: its function would be called with `nothing`. The extension arguments
# are also arguments of the function
function _argument_issues(kind, decls, pre)
    is_on(a) = !isnothing(argument(pre, a))
    isempty(pre.extensions) || return Issue[]
    reason, suggestion = if kind isa StaticConstraint
        is_on(:variable) && return Issue[]
        "need a variable, and there is none", "variable!"
    else
        (is_on(:control) || is_on(:variable)) && return Issue[]
        "need a control or a variable, and there is none", "control! or variable!"
    end
    ls = join((":$l" for (l, _) in decls), ", ")
    return [
        Issue(
            "constraints $ls of kind :$(kind_symbol(kind)) $reason";
            suggestion="call $suggestion, or remove them",
            context="constraints",
        ),
    ]
end

# ---------------------------------------------------------------------------------------
# Entries of the state
# ---------------------------------------------------------------------------------------

"""
$(TYPEDEF)

The function of a strict target, ``q_{rg}(\\tau) = \\varphi``: `d!(val, q, v)` writes the real
parts of the entries `rg` of the state, then their imaginary parts. `rg` is `nothing` for the
whole state, rows for a vector, and `(rows, columns)` for a matrix.

$(TYPEDFIELDS)
"""
struct StateEntries{R}
    "the entries"
    rg::R
end

Base.:(==)(a::StateEntries, b::StateEntries) = isequal(a.rg, b.rg)
Base.hash(a::StateEntries, h::UInt) = hash(a.rg, hash(:StateEntries, h))

_entries(q, ::Nothing) = q
_entries(q, rg::AbstractVector) = view(q, rg)
_entries(q, (i, j)::Tuple) = view(q, i, j)

function (s::StateEntries)(val, q, args::Vararg{Any,N}) where {N}
    E = _entries(q, s.rg)
    k = length(E)
    for (i, z) in enumerate(E)
        val[i] = real(z)
        val[k + i] = imag(z)
    end
    return nothing
end

# A functional as the function of a constraint, in place
struct FunctionalRow{F<:AbstractFunctional}
    functional::F
end
function (r::FunctionalRow)(val, q, args::Vararg{Any,N}) where {N}
    val[1] = r.functional(q)
    return nothing
end
in_place(F::AbstractFunctional) = FunctionalRow(F)
in_place(f) = f

# ---------------------------------------------------------------------------------------
# Declaration
# ---------------------------------------------------------------------------------------

"""
$(TYPEDEF)

Declaration of a `:point` constraint: `lb ≤ d(q(τ), v) ≤ ub`, or a strict target
``q_{rg}(\\tau) = \\varphi``. For a target, `f` is a `StateEntries`, `equals` is ``\\varphi``,
and the bounds are equal: the real parts, then the imaginary parts.

$(TYPEDFIELDS)
"""
struct PointDeclaration{F,T<:Real,E<:Union{Nothing,Array{Complex{T}}}} <:
       AbstractConstraintDeclaration
    "kind"
    kind::PointConstraint
    "name of the time point"
    time::String
    "in-place function `d!(val, q, v)`, a functional, or a `StateEntries`"
    f::F
    "lower bounds"
    lb::Vector{T}
    "upper bounds"
    ub::Vector{T}
    "the target, or `nothing`"
    equals::E
end

function with_time(d::PointDeclaration, time::String)
    return PointDeclaration(d.kind, time, d.f, d.lb, d.ub, d.equals)
end

# a function replaces a target, and the reverse
function Constraints.updated_keywords(d::PointDeclaration, new)
    (isnothing(d.equals) ? :equals : :f) in new && return (; time=d.time)
    return declaration_keywords(d)
end
function Constraints.declaration_keywords(d::PointDeclaration)
    isnothing(d.equals) && return (time=d.time, f=d.f, lb=d.lb, ub=d.ub)
    return (time=d.time, rg=d.f.rg, equals=d.equals)
end

# the functionals and the entries of the state are not functions of the user
_map(w, f) = map_callback(w, f)
_map(w, s::StateEntries) = s
function Basics.map_functions(w, d::PointDeclaration)
    E = d.equals
    e = isnothing(E) ? nothing : copy(E)
    return PointDeclaration(d.kind, d.time, _map(w, d.f), copy(d.lb), copy(d.ub), e)
end

function _time_name(time, context)
    time isa Union{Symbol,AbstractString} || throw(
        IncorrectArgument(
            "time must be the name of a time point, got $(repr(time))";
            suggestion="declare the time with time_point!, and give its name",
            context,
        ),
    )
    nm = string(time)
    nm == "t0" && throw(
        IncorrectArgument(
            "a :point constraint at the initial time, where the state is known";
            suggestion="give \"tf\", or an interior time declared with time_point!",
            context,
        ),
    )
    return nm
end

function Constraints.declare(
    kind::PointConstraint,
    pre::PreModel;
    time="tf",
    f=nothing,
    lb=nothing,
    ub=nothing,
    codim_f=nothing,
    rg=nothing,
    equals=nothing,
)
    ctx = "constraint!(pre, :point)"
    _check_state(kind, pre, ctx)
    nm = _time_name(time, ctx)
    if !isnothing(equals)
        all(isnothing, (f, lb, ub, codim_f)) || throw(
            IncorrectArgument(
                "equals is given with f, lb, ub or codim_f";
                suggestion="give equals (and rg) for a target, or f and its bounds",
                context=ctx,
            ),
        )
        return _target(kind, pre.state, nm, rg, equals, ctx)
    end
    isnothing(rg) || throw(
        IncorrectArgument(
            "rg is given without equals";
            suggestion="rg is for a target; otherwise, write a function f of the state",
            context=ctx,
        ),
    )
    l, u = function_bounds(f, lb, ub, codim_f, ctx)
    f isa AbstractFunctional &&
        length(l) != 1 &&
        throw(
            IncorrectArgument(
                "$(length(l)) bounds are given for a functional, which has one value";
                got="$(length(l)) bounds",
                expected="1 bound",
                suggestion="give one lower and one upper bound",
                context=ctx,
            ),
        )
    return PointDeclaration(kind, nm, f, l, u, nothing)
end

function _target(kind, a, nm, rg, φ, ctx)
    a isa QuantumState || throw(
        PreconditionError(
            "the state must be declared before a target (it gives its size)";
            suggestion="call quantum_state! first",
            context=ctx,
        ),
    )
    r = _entry_range(rg, a, ctx)
    s = _target_size(r, a)
    φ isa UniformScaling && isnothing(r) && (φ = identity_target(φ, a, ctx))
    φ isa Union{Number,AbstractVecOrMat{<:Number}} || throw(
        IncorrectArgument(
            "equals must be a number, a vector or a matrix of numbers, got a $(typeof(φ))";
            got="a $(typeof(φ))",
            suggestion="give equals as a number, a vector or a matrix of numbers",
            context=ctx,
        ),
    )
    # one row or one column can be given as a vector, and one entry as a number
    ok = size(φ) == s || (length(φ) == prod(s) && (1 in s) && ndims(φ) < 2)
    ok || throw(
        IncorrectArgument(
            "equals is $(_shape_text(φ)), and the entries of the state are $(_size_text(s))";
            got=_shape_text(φ),
            expected=_size_text(s),
            suggestion="give equals of the size of the constrained entries",
            context=ctx,
        ),
    )
    C = complex(float(eltype(φ)))
    E = reshape(C[z + zero(C) for z in φ], s)          # no -0.0, and not shared
    all(isfinite, E) || throw(
        IncorrectArgument(
            "equals has an entry that is not finite";
            suggestion="give finite entries",
            context=ctx,
        ),
    )
    check_reachable(E, _has_all_rows(r, a), ctx)
    b = [vec(real(E)); vec(imag(E))]
    return PointDeclaration(kind, nm, StateEntries(r), b, copy(b), E)
end

"""
$(TYPEDSIGNATURES)

The check of a target, for the entries `rg` of the state `a` at all times, with the values `z`.
"""
function check_path_target(a::QuantumState, rg, z::Vector)
    ctx = "constraint!(pre, :path)"
    r = _entry_range(rg, a, ctx)
    T = complex(float(eltype(z)))
    E = reshape(T[x for x in z], _target_size(r, a))
    return check_reachable(E, _has_all_rows(r, a), ctx)
end

_has_all_rows(::Nothing, a) = true
_has_all_rows(r::AbstractVector, a) = length(unique(r)) == dimension(a)
_has_all_rows((i, _)::Tuple, a) = _has_all_rows(i, a)

_shape_text(::Number) = "a number"
_shape_text(φ) = _size_text(size(φ))

# The entries, checked: `nothing`, rows, or `(rows, columns)`
function _entry_range(rg, a::QuantumState, ctx)
    return isnothing(rg) ? nothing : _checked_range(rg, a, ctx)
end
function _checked_range(rg, a::QuantumState{:state}, ctx)
    rg isa Tuple && throw(
        IncorrectArgument(
            "rg is a tuple, and the state is a vector";
            suggestion="give rows",
            context=ctx,
        ),
    )
    return checked_range(rg, dimension(a), ctx)
end
function _checked_range(rg, a::QuantumState, ctx)
    rg isa Tuple{Any,Any} || throw(
        IncorrectArgument(
            "the state is a matrix, and rg is not a pair";
            suggestion="give (rows, columns)",
            context=ctx,
        ),
    )
    return (checked_range(rg[1], dimension(a), ctx), checked_range(rg[2], a.columns, ctx))
end

_target_size(::Nothing, a) = state_size(a)
_target_size(r::AbstractVector, a) = (length(r),)
_target_size((i, j)::Tuple, a) = (length(i), length(j))

# ---------------------------------------------------------------------------------------
# Build
# ---------------------------------------------------------------------------------------

function Constraints.kind_issues(
    kind::PointConstraint, decls::AbstractVector{<:Pair}, pre::PreModel
)
    issues = _state_issues(kind, decls, pre)
    isempty(issues) || return issues
    reg, a = pre.times, pre.state
    for (label, d) in decls
        if !isnothing(reg) && isnothing(find_point(reg, Symbol(d.time)))
            push!(
                issues,
                Issue(
                    "the constraint :$label is at the time point \"$(d.time)\", not declared";
                    suggestion="declare it with time_point!, or update the constraint",
                    context="constraints",
                ),
            )
        end
        if !isnothing(reg) && _is_initial(reg, find_point(reg, Symbol(d.time)))
            push!(issues, _initial_time_issue(label, d.time))
        end
        a isa QuantumState || continue
        what = "the constraint :$label"
        if d.f isa AbstractFunctional
            append!(issues, functional_issues(d.f, a, what))
        elseif d.f isa StateEntries
            append!(issues, _target_issues(d, a, what))
        end
    end
    return issues
end

# a free time has its own component of the variable, which `build` checks
_is_initial(reg, ::Nothing) = false
function _is_initial(reg, p)
    p0 = initial_point(reg)
    return is_fixed(p) && is_fixed(p0) && time_value(p, nothing) == time_value(p0, nothing)
end

function _initial_time_issue(label, time)
    return Issue(
        "the constraint :$label is at \"$time\", the initial time, where the state is known";
        suggestion="remove it, or move the time point",
        context="constraints",
    )
end

# The state may have changed since the declaration. Entries can also be given with bounds.
function _target_issues(d, a, what)
    φ, k = d.equals, dimension(d)
    reason = try
        s = _target_size(_entry_range(d.f.rg, a, ""), a)
        if isnothing(φ)
            k == 2 * prod(s) && return Issue[]
            "$k bounds are given for $(2 * prod(s)) real and imaginary parts"
        else
            size(φ) == s && return Issue[]
            "the target is $(_size_text(size(φ))), and the state $(_size_text(s))"
        end
    catch e
        e isa IncorrectArgument || rethrow()
        e.msg
    end
    suggestion = "update or remove the constraint"
    return [Issue("$what: $reason"; suggestion, context="constraints")]
end

"""
$(TYPEDEF)

The `:point` constraints of a model. Each label has its own time point and its own function,
`d!(val, q, v)`, which writes the rows of the label only.

$(TYPEDFIELDS)
"""
struct PointBlock{T<:Real,F<:NamedTuple,R} <: AbstractConstraintBlock
    "kind"
    kind::PointConstraint
    "lower bounds"
    lb::Vector{T}
    "upper bounds"
    ub::Vector{T}
    "label of each row (one per row)"
    labels::Vector{Vector{Symbol}}
    "rows of each label"
    rows::Dict{Symbol,Vector{Int}}
    "name of the time point of each label"
    times::Dict{Symbol,String}
    "in-place function of each label: its type is known to the compiler for a constant label"
    functions::F
end
# the number of rows is in the type, as for the other blocks
function PointBlock{T}(
    kind, lb, ub, labels, rows, times, functions::F
) where {T<:Real,F<:NamedTuple}
    return PointBlock{T,F,length(lb)}(kind, lb, ub, labels, rows, times, functions)
end
Basics.dimension(::PointBlock{T,F,R}) where {T,F,R} = R

"""
    block_function(block::PointBlock, label)

The in-place function of the constraint `label` of a block of kind `:point`: `d!(val, q, v)`
writes the rows of this label only, `rows(block, label)` in the block, at the time point
`constraint(qu, label).time`. The extension arguments come last.
"""
# inlined, so that the function has a known type for a constant label
@inline function Constraints.block_function(b::PointBlock, label::Symbol)
    rows(b, label)              # an unknown label throws
    return getfield(b.functions, label)
end
function Constraints.block_function(b::PointBlock, label::AbstractString)
    return block_function(b, Symbol(label))
end
function Constraints.block_function(::PointBlock)
    return throw(
        PreconditionError(
            "the constraints of kind :point have one function for each label";
            suggestion="call block_function(block, label)",
            context="block_function",
        ),
    )
end

# A block holds the names of the time points, not their values: other times change nothing in
# it. What `build` checks is that no time point has become the initial one.
function Editing.time_issues(b::PointBlock, reg::TimeRegistry)
    issues = Issue[]
    for label in keys(b.functions)
        time = b.times[label]
        Times.on_point(p -> _is_initial(reg, p), reg, Symbol(time)) &&
            push!(issues, _initial_time_issue(label, time))
    end
    return issues
end

function Constraints.empty_block(kind::PointConstraint)
    return assemble(kind, Pair{Symbol,Any}[], PreModel())
end

function Constraints.assemble(
    kind::PointConstraint, decls::AbstractVector{<:Pair}, pre::PreModel
)
    T = bounds_eltype(decls)
    lb, ub, labels = T[], T[], Vector{Symbol}[]
    rows, times = Dict{Symbol,Vector{Int}}(), Dict{Symbol,String}()
    fs = Any[]
    for (label, d) in decls
        r = (length(lb) + 1):(length(lb) + dimension(d))
        append!(lb, d.lb)
        append!(ub, d.ub)
        append!(labels, [[label] for _ in r])
        rows[label] = collect(r)
        times[label] = d.time
        push!(fs, in_place(d.f))
    end
    functions = NamedTuple{Tuple(first(p) for p in decls)}(Tuple(fs))
    return PointBlock{T}(kind, lb, ub, labels, rows, times, functions)
end

end # module
