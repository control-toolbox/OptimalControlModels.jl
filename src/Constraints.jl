"""
Constraints: the kind interface, the five kinds of the reference API (`:state`,
`:control`, `:variable` boxes; `:path`, `:boundary` nonlinear constraints), and the
merging of box constraints.

A kind is a type reached from its symbol by `constraint_kind(::Val{s})`. It implements
`declare`, `requires`, `assemble`, `kind_issues`, `signature` and `show_math`; core code
never lists the kinds.
"""
module Constraints

using DocStringExtensions
using OrderedCollections: OrderedDict
using ..Basics
import ..Basics: dimension
using ..Arguments
using ..Dynamics: Stacked
using ..PreModels

export AbstractConstraintKind, AbstractBoxKind, AbstractNonlinearKind
export StateBox, ControlBox, VariableBox, PathConstraint, BoundaryConstraint
export AbstractShape, PathShape, EndpointShape
export AbstractConstraintDeclaration, BoxDeclaration, NonlinearDeclaration
export AbstractConstraintBlock, BoxBlock, NonlinearBlock
export constraint_kind, kind_symbol, declare, requires, assemble, kind_issues, signature,
    show_math, empty_block, known_kinds, box_argument, constraint_range
export constraint!, default_label, assemble_constraints, constraints_issues,
    declaration_kind, declaration_keywords, check_bounds

# ---------------------------------------------------------------------------------------
# Kinds and shapes
# ---------------------------------------------------------------------------------------

"""
$(TYPEDEF)

Abstract type of the constraint kinds. A kind implements the kind interface:
`constraint_kind(::Val{s})`, `kind_symbol`, `declare`, `requires`, `assemble`,
`kind_issues`, `signature`, `empty_block` and `show_math`.
"""
abstract type AbstractConstraintKind end

"Abstract type of the box kinds: bounds on components of one argument."
abstract type AbstractBoxKind <: AbstractConstraintKind end

"Abstract type of the nonlinear kinds: bounds on the value of a function."
abstract type AbstractNonlinearKind <: AbstractConstraintKind end

"Box constraints on the state, `:state`."
struct StateBox <: AbstractBoxKind end
"Box constraints on the control, `:control`."
struct ControlBox <: AbstractBoxKind end
"Box constraints on the variable, `:variable`."
struct VariableBox <: AbstractBoxKind end
"Nonlinear path constraints, `:path`, of path shape."
struct PathConstraint <: AbstractNonlinearKind end
"Nonlinear boundary constraints, `:boundary`, of endpoint shape."
struct BoundaryConstraint <: AbstractNonlinearKind end

"Abstract type of the callback shapes."
abstract type AbstractShape end
"Path shape `(t, x, u, v)`."
struct PathShape <: AbstractShape end
"Endpoint shape `(x0, xf, v)`."
struct EndpointShape <: AbstractShape end

"""
    constraint_kind(::Val{s})

The kind registered under the symbol `s`. A new kind adds a method.
"""
function constraint_kind end

constraint_kind(::Val{:state}) = StateBox()
constraint_kind(::Val{:control}) = ControlBox()
constraint_kind(::Val{:variable}) = VariableBox()
constraint_kind(::Val{:path}) = PathConstraint()
constraint_kind(::Val{:boundary}) = BoundaryConstraint()

"""
$(TYPEDSIGNATURES)

Symbols of the registered kinds, read from the methods of `constraint_kind`.
"""
function known_kinds()
    ks = Symbol[]
    for m in methods(constraint_kind)
        sig = Base.unwrap_unionall(m.sig)
        length(sig.parameters) == 2 || continue
        V = sig.parameters[2]
        V isa DataType && V <: Val && length(V.parameters) == 1 || continue
        s = V.parameters[1]
        s isa Symbol && push!(ks, s)
    end
    return sort!(ks)
end

# Unknown symbols: the fallback throws (more specific methods win). Its parameter is a
# type variable, so `known_kinds` skips it. Dispatch keeps the check free for a constant
# symbol, where `hasmethod` cost a run-time call.
function constraint_kind(::Val{s}) where {s}
    throw(
        IncorrectArgument(
            "unknown constraint kind :$s";
            suggestion="use one of the known kinds: " * join(":" .* string.(known_kinds()), ", "),
            context="constraint kind",
        ),
    )
end

constraint_kind(s::Symbol) = constraint_kind(Val(s))

"""
    kind_symbol(kind)

The symbol under which `kind` is registered.
"""
function kind_symbol end
kind_symbol(::StateBox) = :state
kind_symbol(::ControlBox) = :control
kind_symbol(::VariableBox) = :variable
kind_symbol(::PathConstraint) = :path
kind_symbol(::BoundaryConstraint) = :boundary

"""
    requires(kind)

The parts of the pre-model (symbols of `is_declared`) that must be declared before a
constraint of this kind.
"""
function requires end
requires(::StateBox) = (:state,)
requires(::ControlBox) = (:control,)
requires(::VariableBox) = (:variable,)
requires(::AbstractNonlinearKind) = ()

"""
    box_argument(kind)

The argument bounded by a box kind (`:state`, `:control`, `:variable`).
"""
function box_argument end
box_argument(::StateBox) = :state
box_argument(::ControlBox) = :control
box_argument(::VariableBox) = :variable

"""
    signature(kind)

The callback shape of a nonlinear kind: `PathShape()` or `EndpointShape()`.
"""
function signature end
signature(::PathConstraint) = PathShape()
signature(::BoundaryConstraint) = EndpointShape()

"""
    show_math(io, kind, block)

Display of a block of constraints of this kind (methods in `Display`).
"""
function show_math end

# ---------------------------------------------------------------------------------------
# Declarations
# ---------------------------------------------------------------------------------------

"Abstract type of the declaration of one constraint."
abstract type AbstractConstraintDeclaration end

"""
$(TYPEDEF)

Declaration of a box constraint: bounds `lb ≤ a[rg] ≤ ub` on the argument `a` of the
kind. `rg` is `nothing` for the whole argument.

$(TYPEDFIELDS)
"""
struct BoxDeclaration{K<:AbstractBoxKind,R,T<:Real} <: AbstractConstraintDeclaration
    "kind"
    kind::K
    "components bounded (`nothing` for all)"
    rg::R
    "lower bounds"
    lb::Vector{T}
    "upper bounds"
    ub::Vector{T}
end

"""
$(TYPEDEF)

Declaration of a nonlinear constraint `lb ≤ f(…) ≤ ub`, `f` in place with the shape of
the kind.

$(TYPEDFIELDS)
"""
struct NonlinearDeclaration{K<:AbstractNonlinearKind,F,T<:Real} <:
       AbstractConstraintDeclaration
    "kind"
    kind::K
    "in-place function"
    f::F
    "lower bounds"
    lb::Vector{T}
    "upper bounds"
    ub::Vector{T}
end

dimension(d::AbstractConstraintDeclaration) = length(d.lb)

# Bounds are compared with `isequal`, consistent with `hash` (-0.0 and 0.0 differ).
function Base.:(==)(a::BoxDeclaration, b::BoxDeclaration)
    return a.kind == b.kind && a.rg == b.rg && isequal(a.lb, b.lb) && isequal(a.ub, b.ub)
end
function Base.:(==)(a::NonlinearDeclaration, b::NonlinearDeclaration)
    return a.kind == b.kind && a.f === b.f && isequal(a.lb, b.lb) && isequal(a.ub, b.ub)
end

Base.copy(d::BoxDeclaration) = BoxDeclaration(d.kind, d.rg, copy(d.lb), copy(d.ub))
Base.copy(d::NonlinearDeclaration) = NonlinearDeclaration(d.kind, d.f, copy(d.lb), copy(d.ub))

"""
    declaration_keywords(d)

The keywords of `constraint!` that give back the declaration `d` with `declare`, as a
`NamedTuple`. `update_constraint!` merges new values into them.
"""
function declaration_keywords end
declaration_keywords(d::BoxDeclaration) = (rg=d.rg, lb=d.lb, ub=d.ub)
declaration_keywords(d::NonlinearDeclaration) = (f=d.f, lb=d.lb, ub=d.ub)

"""
    declaration_kind(d)

The kind of the declaration `d`; by default its field `kind`. A declaration type of an
extension without this field adds a method.
"""
declaration_kind(d::AbstractConstraintDeclaration) = d.kind
function Base.hash(d::BoxDeclaration, h::UInt)
    return hash(d.ub, hash(d.lb, hash(d.rg, hash(d.kind, hash(:BoxDeclaration, h)))))
end
function Base.hash(d::NonlinearDeclaration, h::UInt)
    return hash(d.ub, hash(d.lb, hash(objectid(d.f), hash(d.kind, hash(:NonlinearDeclaration, h)))))
end

function _vector(b, what, context)
    b isa Real && return [b]
    b isa AbstractVector{<:Real} && return collect(b)
    throw(IncorrectArgument("$what must be a real number or a vector of real numbers"; context=context))
end

"""
    check_bounds(lb, ub, context)

Check and normalise the bounds given to `constraint!`: at least one given (the other
infinite), numbers or vectors of the same length, no NaN, `lb ≤ ub`; returns two vectors
of floats. A helper for the `declare` method of a kind.
"""
function check_bounds(lb, ub, context)
    isnothing(lb) && isnothing(ub) && throw(
        IncorrectArgument("no bound given"; suggestion="give lb, ub, or both", context=context)
    )
    l = isnothing(lb) ? nothing : _vector(lb, "lb", context)
    u = isnothing(ub) ? nothing : _vector(ub, "ub", context)
    T = float(promote_type(eltype(something(l, u)), eltype(something(u, l))))
    l = isnothing(l) ? fill(T(-Inf), length(u)) : convert(Vector{T}, l)
    u = isnothing(u) ? fill(T(Inf), length(l)) : convert(Vector{T}, u)
    length(l) == length(u) || throw(
        IncorrectArgument("lb has length $(length(l)) and ub length $(length(u))"; context=context)
    )
    isempty(l) && throw(IncorrectArgument("empty bounds"; context=context))
    (any(isnan, l) || any(isnan, u)) && throw(IncorrectArgument("NaN bound"; context=context))
    bad = findall(l .> u)
    isempty(bad) || throw(
        IncorrectArgument(
            "lb > ub at rows $bad";
            suggestion="give lb ≤ ub componentwise",
            context=context,
        ),
    )
    return l, u
end

function _range(rg, n, context)
    r = rg isa Integer ? (Int(rg):Int(rg)) : rg
    r isa OrdinalRange{<:Integer} || throw(
        IncorrectArgument("rg must be an integer or a range of integers"; context=context)
    )
    isempty(r) && throw(IncorrectArgument("empty range rg"; context=context))
    (minimum(r) ≥ 1 && maximum(r) ≤ n) || throw(
        IncorrectArgument("range $r is outside 1:$n"; context=context)
    )
    allunique(r) || throw(IncorrectArgument("range $r repeats a component"; context=context))
    return r
end

"""
    constraint_range(d::BoxDeclaration, n)

Components bounded by a box declaration, for an argument of dimension `n`.
"""
constraint_range(d::BoxDeclaration, n::Integer) = isnothing(d.rg) ? (1:n) : d.rg

function _argument_dimension(pre::PreModel, what::Symbol)
    a = argument(pre, what)
    return isnothing(a) ? 0 : dimension(a)
end

function _no_other_keywords(kw, context)
    isempty(kw) || throw(
        IncorrectArgument(
            string("unknown keyword ", join(String[string(k) for k in keys(kw)], ", ")::String);
            suggestion="use rg, f, lb, ub, codim_f, label",
            context=context,
        ),
    )
    return nothing
end

"""
    declare(kind, pre; rg, f, lb, ub, codim_f)

Check and normalise the keywords of `constraint!` for `kind`, against the pre-model
`pre`, and return a declaration.
"""
function declare end

function declare(
    kind::AbstractBoxKind, pre::PreModel; rg=nothing, f=nothing, lb=nothing, ub=nothing,
    codim_f=nothing, kw...,
)
    ctx = "constraint!(pre, :$(kind_symbol(kind)))"
    _no_other_keywords(kw, ctx)
    isnothing(f) || throw(IncorrectArgument("f is not accepted by a box constraint"; suggestion="use :path or :boundary", context=ctx))
    isnothing(codim_f) || throw(IncorrectArgument("codim_f is not accepted by a box constraint"; context=ctx))
    n = _argument_dimension(pre, box_argument(kind))
    r = isnothing(rg) ? nothing : _range(rg, n, ctx)
    l, u = check_bounds(lb, ub, ctx)
    d = isnothing(r) ? n : length(r)
    length(l) == d || throw(
        IncorrectArgument(
            "bounds of length $(length(l)) for $d components";
            suggestion="give one bound per component of rg",
            context=ctx,
        ),
    )
    return BoxDeclaration(kind, r, l, u)
end

function declare(
    kind::AbstractNonlinearKind, pre::PreModel; rg=nothing, f=nothing, lb=nothing,
    ub=nothing, codim_f=nothing, kw...,
)
    ctx = "constraint!(pre, :$(kind_symbol(kind)))"
    _no_other_keywords(kw, ctx)
    isnothing(rg) || throw(IncorrectArgument("rg is not accepted by a nonlinear constraint"; context=ctx))
    isnothing(f) && throw(IncorrectArgument("f is required"; context=ctx))
    l, u = check_bounds(lb, ub, ctx)
    if !isnothing(codim_f)
        codim_f == length(l) || throw(
            IncorrectArgument(
                "codim_f = $codim_f differs from the length $(length(l)) of the bounds";
                context=ctx,
            ),
        )
    end
    return NonlinearDeclaration(kind, f, l, u)
end

# ---------------------------------------------------------------------------------------
# constraint!
# ---------------------------------------------------------------------------------------

"""
$(TYPEDSIGNATURES)

The default label of a new constraint of kind `s`: `Symbol(s, "_", k)` with the smallest
`k ≥ 1` not already used.
"""
function default_label(pre::PreModel, s::Symbol)
    k = 1
    while haskey(pre.constraints, Symbol(s, "_", k))
        k += 1
    end
    return Symbol(s, "_", k)
end

function _check_requires(pre::PreModel, kind, context)
    for w in requires(kind)
        is_declared(pre, w) || throw(
            PreconditionError(
                "$w must be declared before a constraint of kind :$(kind_symbol(kind))";
                suggestion="call $(w)! first",
                context=context,
            ),
        )
    end
    return nothing
end

"""
    constraint!(pre, kind; rg, f, lb, ub, label, codim_f)

Declare one constraint of kind `kind` (a `Symbol`: `:state`, `:control`, `:variable`,
`:path`, `:boundary`, or a kind added by an extension). See the specification for the
keywords of each kind. `label` is unique; by default `Symbol(kind, "_", k)`.
"""
function constraint!(pre::PreModel, s::Symbol; label::Union{Nothing,Symbol}=nothing, kw...)
    kind = constraint_kind(s)
    ctx = "constraint!(pre, :$s)"
    _check_requires(pre, kind, ctx)
    lab = isnothing(label) ? default_label(pre, s) : label
    haskey(pre.constraints, lab) && throw(
        PreconditionError(
            "a constraint labelled :$lab is already declared";
            suggestion="choose another label, or use update_constraint! or remove_constraint!",
            context=ctx,
        ),
    )
    pre.constraints[lab] = declare(kind, pre; kw...)
    return nothing
end

# ---------------------------------------------------------------------------------------
# Blocks
# ---------------------------------------------------------------------------------------

"Abstract type of a block: the constraints of one kind, merged at build."
abstract type AbstractConstraintBlock end

"""
$(TYPEDEF)

Box constraints of one kind: rows `lb[i] ≤ a[indices[i]] ≤ ub[i]`, indices sorted and
distinct; `labels[i]` are the labels that declare row `i` (aliases after merging), and
`rows[label]` the rows of a label.

$(TYPEDFIELDS)
"""
struct BoxBlock{K<:AbstractBoxKind,T<:Real} <: AbstractConstraintBlock
    "kind"
    kind::K
    "components bounded, sorted"
    indices::Vector{Int}
    "lower bounds"
    lb::Vector{T}
    "upper bounds"
    ub::Vector{T}
    "labels of each row"
    labels::Vector{Vector{Symbol}}
    "rows of each label"
    rows::Dict{Symbol,Vector{Int}}
end

"""
$(TYPEDEF)

Nonlinear constraints of one kind, stacked: `f!(val, args...)` writes all rows,
`lb ≤ val ≤ ub`; `labels[i]` is the label of row `i`, and `rows[label]` the rows of a
label.

$(TYPEDFIELDS)
"""
struct NonlinearBlock{K<:AbstractNonlinearKind,F,T<:Real} <: AbstractConstraintBlock
    "kind"
    kind::K
    "stacked in-place function"
    f!::F
    "lower bounds"
    lb::Vector{T}
    "upper bounds"
    ub::Vector{T}
    "label of each row (one per row)"
    labels::Vector{Vector{Symbol}}
    "rows of each label"
    rows::Dict{Symbol,Vector{Int}}
end

dimension(b::AbstractConstraintBlock) = length(b.lb)

"""
    empty_block(kind)

The block of a kind with no constraint, of dimension 0.
"""
function empty_block end
empty_block(kind::AbstractBoxKind) = _empty_box(kind)
empty_block(kind::AbstractNonlinearKind) = _empty_nonlinear(kind)

# One block per singleton kind, built once: getters of an absent kind then return a
# constant (blocks are read-only by contract) instead of allocating at each call.
@generated function _empty_box(kind::K) where {K<:AbstractBoxKind}
    isdefined(K, :instance) || return :(_new_empty_box(kind))
    return QuoteNode(_new_empty_box(K.instance))
end
_new_empty_box(kind) = BoxBlock(kind, Int[], Float64[], Float64[], Vector{Symbol}[], Dict{Symbol,Vector{Int}}())

@generated function _empty_nonlinear(kind::K) where {K<:AbstractNonlinearKind}
    isdefined(K, :instance) || return :(_new_empty_nonlinear(kind))
    return QuoteNode(_new_empty_nonlinear(K.instance))
end
function _new_empty_nonlinear(kind)
    return NonlinearBlock(
        kind, Stacked((), ()), Float64[], Float64[], Vector{Symbol}[], Dict{Symbol,Vector{Int}}()
    )
end


_eltype(decls) = isempty(decls) ? Float64 : promote_type((eltype(last(d).lb) for d in decls)...)

"""
    assemble(kind, decls, pre)

Merge the declarations `decls` (a vector of `label => declaration` pairs, in declaration
order) of one kind into one immutable block. Called by `build` once `kind_issues` found
nothing.
"""
function assemble end

function assemble(kind::AbstractBoxKind, decls::AbstractVector{<:Pair}, pre::PreModel)
    T = _eltype(decls)
    a = argument(pre, box_argument(kind))::AbstractArgument   # kind_issues checked it
    n = dimension(a)
    pos = Dict{Int,Int}()
    idx, lb, ub, labs = Int[], T[], T[], Vector{Symbol}[]
    for (label, d) in decls
        for (j, c) in enumerate(constraint_range(d, n))
            if haskey(pos, c)
                i = pos[c]
                lb[i] = max(lb[i], d.lb[j])
                ub[i] = min(ub[i], d.ub[j])
                push!(labs[i], label)
            else
                push!(idx, c); push!(lb, d.lb[j]); push!(ub, d.ub[j]); push!(labs, [label])
                pos[c] = length(idx)
            end
        end
    end
    for i in eachindex(idx)
        length(labs[i]) > 1 && @warn "box constraints merged on component $(components(a)[idx[i]]) of the $(box_argument(kind)): bounds intersected" labels = labs[i]
    end
    p = sortperm(idx)
    idx, lb, ub, labs = idx[p], lb[p], ub[p], labs[p]
    rows = Dict{Symbol,Vector{Int}}()
    for (i, ls) in enumerate(labs), l in ls
        push!(get!(rows, l, Int[]), i)
    end
    return BoxBlock(kind, idx, lb, ub, labs, rows)
end

function assemble(kind::AbstractNonlinearKind, decls::AbstractVector{<:Pair}, pre::PreModel)
    T = _eltype(decls)
    lb, ub, labs = T[], T[], Vector{Symbol}[]
    ranges, fs = UnitRange{Int}[], Any[]
    rows = Dict{Symbol,Vector{Int}}()
    for (label, d) in decls
        k = length(lb)
        r = (k + 1):(k + dimension(d))
        push!(ranges, r); push!(fs, d.f)
        append!(lb, d.lb); append!(ub, d.ub)
        append!(labs, [[label] for _ in r])
        rows[label] = collect(r)
    end
    return NonlinearBlock(kind, Stacked(Tuple(ranges), Tuple(fs)), lb, ub, labs, rows)
end

"""
    kind_issues(kind, decls, pre)

Inconsistencies of the declarations `decls` of one kind with the pre-model `pre`, as a
vector of `Issue`: requirements, ranges and bounds against the current dimensions, empty
merged boxes. Run by `build` and `validate` before `assemble`.
"""
function kind_issues end

function _requires_issues(kind, decls, pre)
    issues = Issue[]
    for w in requires(kind)
        is_declared(pre, w) || push!(
            issues,
            Issue(
                "constraints $(join(":" .* string.(first.(decls)), ", ")) of kind :$(kind_symbol(kind)) need the $w, not declared";
                suggestion="declare the $w or remove these constraints",
                context="constraints",
            ),
        )
    end
    return issues
end

function kind_issues(kind::AbstractBoxKind, decls::AbstractVector{<:Pair}, pre::PreModel)
    issues = _requires_issues(kind, decls, pre)
    isempty(issues) || return issues
    n = _argument_dimension(pre, box_argument(kind))
    T = _eltype(decls)
    lo, hi, who = Dict{Int,T}(), Dict{Int,T}(), Dict{Int,Vector{Symbol}}()
    for (label, d) in decls
        r = constraint_range(d, n)
        if !isnothing(d.rg) && maximum(r) > n
            push!(issues, Issue("constraint :$label bounds components $r, outside 1:$n"; suggestion="update or remove the constraint", context="constraints"))
            continue
        end
        if length(r) != dimension(d)
            push!(issues, Issue("constraint :$label has $(dimension(d)) bounds for $(length(r)) components"; suggestion="update or remove the constraint", context="constraints"))
            continue
        end
        for (j, c) in enumerate(r)
            lo[c] = max(get(lo, c, T(-Inf)), d.lb[j])
            hi[c] = min(get(hi, c, T(Inf)), d.ub[j])
            push!(get!(who, c, Symbol[]), label)
        end
    end
    a = argument(pre, box_argument(kind))::AbstractArgument   # requirement checked above
    for c in sort!(collect(keys(lo)))
        lo[c] > hi[c] && push!(
            issues,
            Issue(
                "box constraints $(join(":" .* string.(who[c]), ", ")) on component $(components(a)[c]) of the $(box_argument(kind)) have an empty intersection [$(lo[c]), $(hi[c])]";
                suggestion="relax the bounds of the constraints on this component",
                context="constraints",
            ),
        )
    end
    return issues
end

function kind_issues(kind::AbstractNonlinearKind, decls::AbstractVector{<:Pair}, pre::PreModel)
    return _requires_issues(kind, decls, pre)
end

# ---------------------------------------------------------------------------------------
# All kinds
# ---------------------------------------------------------------------------------------

# Declarations grouped by kind symbol, kinds in order of first declaration.
function _by_kind(pre::PreModel)
    groups = OrderedDict{Symbol,Tuple{Any,Vector{Pair{Symbol,Any}}}}()
    for (label, d) in pre.constraints
        k = declaration_kind(d)
        s = kind_symbol(k)
        g = get!(groups, s) do
            (k, Pair{Symbol,Any}[])
        end
        push!(g[2], label => d)
    end
    return groups
end

"""
$(TYPEDSIGNATURES)

Inconsistencies of all the constraints of the pre-model.
"""
function constraints_issues(pre::PreModel)
    issues = Issue[]
    for (_, (kind, decls)) in _by_kind(pre)
        append!(issues, kind_issues(kind, decls, pre))
    end
    return issues
end

"""
$(TYPEDSIGNATURES)

The `NamedTuple` of blocks of the pre-model, keyed by kind symbol, with only the kinds
present, in order of first declaration.
"""
function assemble_constraints(pre::PreModel)
    groups = _by_kind(pre)
    ks = Tuple(keys(groups))
    blocks = Tuple(assemble(kind, decls, pre) for (kind, decls) in values(groups))
    return NamedTuple{ks}(blocks)
end

end # module
