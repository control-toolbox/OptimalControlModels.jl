"""
Definition of a problem by the statements of blocks: one record per statement, which says
what it declared, so that a record is known to be obsolete when the problem has changed.
"""
module Definitions

using DocStringExtensions: TYPEDEF, TYPEDFIELDS, TYPEDSIGNATURES
using ..Basics
using ..Dynamics
using ..Times
using ..PreModels
using ..PreModels: AbstractPart
using ..Constraints
using ..Models
using ..Syntax: Statement, Captured, Derivative, statement_text, text
using ..Resolution: NameTable, StatementFunction, meaning
using ..Models: collect_callbacks, _dimensions, _known_time_dependence
using ..Basics: obsolete_reason, unfit_reason
using ..PreModels: PreModels, current_definition, without_time
using ..Models: Models, expression
using ..Editing: Editing

export StatementRecord, StatementDefinition
export statements, has_complete_definition

"""
$(TYPEDEF)

What a statement declared. `item` is `(:variable,)`, `(:time,)`, `(:state,)`,
`(:control,)`, `(:dynamics,)`, `(:dynamics, rows)`, `(:objective,)`, `(:constraint, label)`,
or begins with the key of a part (see `AbstractPart`).

The fields `item`, `source`, `expanded`, `line` and `formulas` can be read. The others are
internal: they tell whether the statement still holds.

$(TYPEDFIELDS)
"""
struct StatementRecord
    "the item declared"
    item::Tuple
    "the statement, as written"
    source::Any
    "the statement, aliases replaced"
    expanded::Any
    "where it is written"
    line::LineNumberNode
    "its formulas: `:f` (dynamics, constraint), or the keyword of `objective!`"
    formulas::Dict{Symbol,Any}
    "what the item was in the problem, when declared"
    made::Any
    "meaning of the names of the statement, when declared"
    names::Dict{Symbol,Any}
    "initial and final times, when a formula uses them, and the names of the statement that are
    also in the declaration of the time"
    times::Any
end

function Base.show(io::IO, r::StatementRecord)
    return print(io, "StatementRecord(", statement_text(r.source), ")")
end

"""
$(TYPEDEF)

Definition of a problem by statements; see `statements`.

$(TYPEDFIELDS)
"""
struct StatementDefinition <: AbstractDefinition
    "one record per statement"
    records::Vector{StatementRecord}
    "names of the interior times that the statements declared by using them"
    times::Vector{String}
end

_copy(e) = e
_copy(e::Expr) = copy(e)
_copy(d::AbstractConstraintDeclaration) = copy(d)
function Base.copy(r::StatementRecord)
    formulas = Dict{Symbol,Any}(k => _copy(e) for (k, e) in r.formulas)
    return StatementRecord(
        r.item,
        _copy(r.source),
        _copy(r.expanded),
        r.line,
        formulas,
        _copy(r.made),
        copy(r.names),
        r.times,
    )
end
function Base.copy(d::StatementDefinition)
    return StatementDefinition(map(copy, d.records), copy(d.times))
end

# the items themselves are compared by the models
_key(r::StatementRecord) = (r.item, r.expanded)
function Base.:(==)(a::StatementDefinition, b::StatementDefinition)
    return map(_key, a.records) == map(_key, b.records)
end
function Base.hash(d::StatementDefinition, h::UInt)
    isempty(d.records) && return hash(EmptyDefinition(), h)
    return hash(map(_key, d.records), hash(:StatementDefinition, h))
end
# without record (an edit that keeps the type of the model may leave none): no definition
Base.:(==)(a::StatementDefinition, ::EmptyDefinition) = isempty(a.records)
Base.:(==)(a::EmptyDefinition, b::StatementDefinition) = b == a
Models.is_empty_definition(d::StatementDefinition) = isempty(d.records)

# ---------------------------------------------------------------------------------------
# Live and obsolete records
# ---------------------------------------------------------------------------------------

"What the item is in the pre-model, or `nothing`. Each type of item has a method of `current_argument`."
function current_item(pre::PreModel, item::Tuple)
    return current_argument(Val(item[1]), pre, item[2:end]...)
end

current_argument(::Val{:state}, pre) = pre.state
current_argument(::Val{:control}, pre) = pre.control
current_argument(::Val{:variable}, pre) = pre.variable
function current_argument(::Val{:time}, pre)
    ta = pre.time
    return isnothing(ta) ? nothing : (name(ta), _end_times(pre))
end
function current_argument(::Val{:dynamics}, pre)
    return pre.dynamics isa PartialDynamics ? nothing : pre.dynamics
end
function current_argument(::Val{:dynamics}, pre, rows)
    d = pre.dynamics
    d isa PartialDynamics || return nothing
    k = findfirst(p -> first(p) == rows, d.parts)
    return isnothing(k) ? nothing : last(d.parts[k])
end
current_argument(::Val{:objective}, pre) = pre.objective
current_argument(::Val{:constraint}, pre, label) = get(pre.constraints, label, nothing)

function _end_times(pre::PreModel)
    reg = pre.times
    return isnothing(reg) ? nothing : (initial_point(reg), final_point(reg))
end

# The text of a statement is read with the names of the problem: they must mean what they
# meant, and `x(0)` must still be the initial state.
function _is_live(r::StatementRecord, pre::PreModel, tab::NameTable)
    c = current_item(pre, r.item)
    isnothing(c) && return false
    (c === r.made || c == r.made) || return false
    isnothing(r.times) || first(r.times) == _end_times(pre) || return false
    r.item[1] in (:dynamics, :objective, :constraint) &&
        _is_obsolete(c, pre) &&
        return false
    return all(meaning(tab, s) == m for (s, m) in r.names)
end

# a function whose arguments have changed (`build` refuses it); a piece of dynamics is one
function _is_obsolete(@nospecialize(c), pre::PreModel)
    dims = _dimensions(pre)
    c isa StatementFunction && return !isnothing(obsolete_reason(c, dims))
    return any(collect_callbacks(c)) do b
        return !isnothing(obsolete_reason(b.f, dims; rows=b.rows)) ||
               !isnothing(unfit_reason(b.f, pre.state))
    end
end

"""
$(TYPEDSIGNATURES)

The definition without its obsolete records: those whose item was removed or declared again
by other means, or whose names have another meaning now.
"""
function PreModels.current_definition(d::StatementDefinition, pre::PreModel)
    tab = NameTable(pre)
    rs = filter(r -> _is_live(r, pre, tab), d.records)
    # `x(T)` can be read again only if `T` is still in the declaration of the time
    if any(r -> r.item == (:time,), rs)
        given = time_names(rs)
        filter!(r -> isnothing(r.times) || issubset(last(r.times), given), rs)
    end
    isempty(rs) && return EmptyDefinition()
    # the constraints in the order of the problem
    ks = findall(r -> r.item[1] === :constraint, rs)
    position = Dict(l => k for (k, l) in enumerate(constraint_labels(pre)))
    rs[ks] = sort(rs[ks]; by=r -> position[r.item[2]])
    return StatementDefinition(rs, d.times)
end

# The records that an edit of the numbers of a model makes obsolete; the result is a
# StatementDefinition, possibly without record, so that the type of the model is kept
Editing.follows_edits(::StatementDefinition) = true
function Editing.without_constraint(d::StatementDefinition, label::Symbol)
    return StatementDefinition(filter(r -> !_declares(r.item, label), d.records), d.times)
end
function _declares(@nospecialize(item::Tuple), label::Symbol)
    return item isa Tuple{Symbol,Symbol} && item[1] === :constraint && item[2] === label
end
# `items` are `(:dynamics,)`, `(:dynamics, rows)`, `(:objective,)` or `(:constraint, label)`
function Editing.without_items(d::StatementDefinition, items::Vector{Any})
    keep(r) = !any(i -> _same_item(r.item, i), items)
    return StatementDefinition(filter(keep, d.records), d.times)
end
function _same_item(@nospecialize(a), @nospecialize(b))
    a isa Tuple{Symbol} && b isa Tuple{Symbol} && return a[1] === b[1]
    a isa Tuple{Symbol,Symbol} &&
        b isa Tuple{Symbol,Symbol} &&
        return a[1] === b[1] && a[2] === b[2]
    a isa Tuple{Symbol,UnitRange{Int}} &&
        b isa Tuple{Symbol,UnitRange{Int}} &&
        return a[2] == b[2]
    a isa Tuple{Symbol,Vector{Int}} &&
        b isa Tuple{Symbol,Vector{Int}} &&
        return a[2] == b[2]
    return false
end
function Editing.without_end_times(d::StatementDefinition)
    keep(r) = !(r.item isa Tuple{Symbol} && r.item[1] === :time) && r.times === nothing
    return StatementDefinition(filter(keep, d.records), d.times)
end

statement_records(d::AbstractDefinition) = StatementRecord[]
statement_records(d::StatementDefinition) = d.records

"The names of the interior times that the statements declared by using them."
statement_times(d::AbstractDefinition) = String[]
statement_times(d::StatementDefinition) = d.times
function PreModels.without_time(d::StatementDefinition, nm::String)
    return StatementDefinition(d.records, filter(!=(nm), d.times))
end
function record_times!(pre::PreModel, times)
    d = pre.definition
    d isa StatementDefinition && (pre.definition = StatementDefinition(d.records, times))
    return nothing
end

"""
    statements(ocp)
    statements(pre)

The statements that define the problem, as `StatementRecord`s: those of the blocks from
which it was written that still hold. Empty for a problem written with the functional API.
"""
statements(x::Union{AbstractModel,PreModel}) = statement_records(definition(x))

"The names in the declaration of the time, as `T` in `t ∈ [0, T], time`."
function time_names(rs::Vector{StatementRecord})
    out = Set{Symbol}()
    for r in rs
        r.item == (:time,) && _time_names!(out, r.expanded)
    end
    return out
end
# the interpolated ones included: after `t ∈ [0, $T], time`, `x(T)` is clear
_time_names!(out, e) = e isa Symbol && push!(out, e)
_time_names!(out, e::Expr) = foreach(a -> _time_names!(out, a), e.args)

"Symbols of an expression, except the interpolated ones."
function symbols!(out, e)
    e isa Symbol && push!(out, e)
    e isa Expr && e.head !== :$ && foreach(a -> symbols!(out, a), e.args)
    return out
end
symbols!(out, c::Captured) = symbols!(out, c.expr)
symbols!(out, d::Derivative) = symbols!(out, d.target)

"""
$(TYPEDSIGNATURES)

Record that the statement `s` declared `item`, with its formulas and what they use.
"""
function record!(pre::PreModel, s::Statement, item::Tuple, formulas, uses, tab::NameTable)
    made = current_item(pre, item)
    isnothing(made) && return nothing       # replaced in the same block by another item
    symbols = Set{Symbol}()
    foreach(p -> symbols!(symbols, p), s.parts)
    symbols!(symbols, s.derivative)
    names = Dict{Symbol,Any}(n => meaning(tab, n) for n in symbols)
    times = if isdisjoint(uses, (:initial, :final, :interior))
        nothing
    else
        (_end_times(pre), intersect(symbols, tab.given))
    end
    r = StatementRecord(
        item,
        s.source,
        _without_replace(s.expanded),
        s.line,
        Dict{Symbol,Any}(formulas),
        made,
        names,
        times,
    )
    old = statement_records(pre.definition)
    rs = filter(x -> x.item != item, old)
    times = statement_times(pre.definition)
    definition!(pre, StatementDefinition(push!(rs, r), times); replace=true)
    return nothing
end

# `…, replace` says how the statement was applied, not what it declares
_without_replace(e) = e
function _without_replace(e::Expr)
    e.head === :(=) && return Expr(:(=), e.args[1], _without_replace(e.args[2]))
    (e.head === :tuple && e.args[end] === :replace) || return e
    args = e.args[1:(end - 1)]
    return length(args) == 1 ? args[1] : Expr(:tuple, args...)
end

# ---------------------------------------------------------------------------------------
# Completeness
# ---------------------------------------------------------------------------------------

"""
    has_complete_definition(ocp)
    has_complete_definition(pre)

Whether the statements define the whole problem: every argument, the time, the dynamics, the
cost and every constraint come from a statement that still holds. The block
`expression(ocp)`, given to `@def`, then defines the same problem. It is `false` as soon as a
part was declared with the functional API.
"""
has_complete_definition(ocp::AbstractModel) = has_complete_definition(PreModel(ocp))
function has_complete_definition(pre::PreModel)
    # extensions, and a time dependence other than the one that the statements show, are not
    # in them
    isempty(pre.extensions) || return false
    _known_time_dependence(pre) === (time_dependence(pre), true) || return false
    reg = pre.times
    isnothing(reg) ||
        isempty(interior_points(reg)) ||
        gives_interior_times(pre.state, pre) ||
        return false
    items = Set{Any}(r.item for r in statements(pre))
    return all(in(items), _items(pre)) && all(p -> is_written(p, items), values(pre.parts))
end

"""
    gives_interior_times(state, pre)

Whether the block of the statements of `pre` gives its interior times, with the same names. With
a real state, no statement declares them.
"""
gives_interior_times(state, pre::PreModel) = false

"Whether statements that declare the `items` declare the part."
is_written(::AbstractPart, items) = false

# the items of a problem; those that no statement can declare are in no record
function _items(pre::PreModel)
    items = Any[(:time,), (:state,), (:objective,)]
    isnothing(pre.control) || push!(items, (:control,))
    isnothing(pre.variable) || push!(items, (:variable,))
    d = pre.dynamics
    if d isa PartialDynamics
        append!(items, ((:dynamics, first(p)) for p in d.parts))
    else
        push!(items, (:dynamics,))
    end
    append!(items, ((:constraint, l) for l in keys(pre.constraints)))
    return items
end

# ---------------------------------------------------------------------------------------
# Formulas and expression
# ---------------------------------------------------------------------------------------

"""
$(TYPEDSIGNATURES)

The texts of the formulas of a definition, by item; for the cost, by keyword of `objective!`.
"""
function formulas(d::AbstractDefinition)
    out = Dict{Any,String}()
    for r in statement_records(d), (k, e) in r.formulas
        integral = !(k in (:f, :mayer))
        sum = integral && e isa Expr && e.head === :call && e.args[1] in (:+, :-)
        out[k === :f ? r.item : k] = sum ? "($(text(e)))" : text(e)
    end
    return out
end

"""
$(TYPEDSIGNATURES)

A block made of the statements, aliases replaced: given to `@def` where the names of the
user have the same values, it defines what the statements define: the whole problem when
`has_complete_definition` holds, otherwise the part that comes from statements.
"""
function Models.expression(d::StatementDefinition)
    isempty(d.records) && return nothing
    used = Set{Symbol}()
    out = Any[]
    for r in d.records
        e = _copy(r.expanded)
        if r.item[1] === :constraint
            l = r.item[2]
            e = _with_label(e, l, r.made, used)
            push!(used, l)
        end
        push!(out, e)
    end
    return Expr(:block, out...)
end

# a label given by default is written when the block would give another one
function _with_label(e, l, d, used)
    e isa Expr && e.head === :tuple && return e
    kind = kind_symbol(declaration_kind(d))
    k = 1
    while Symbol(kind, "_", k) in used
        k += 1
    end
    return Symbol(kind, "_", k) === l ? e : Expr(:tuple, e, l)
end

end # module
