"""
Editing operations: on a pre-model, remove or update a constraint; on a built model,
return a new model with a constraint added, removed or updated, or with any edit
(`rebuild`).
"""
module Editing

using DocStringExtensions: TYPEDSIGNATURES
using ..Basics
using ..PreModels
using ..Constraints
using ..Constraints: AbstractConstraintKind
using ..Models
using ..Basics: Basics, map_functions
using ..Times: Times, TimeRegistry, FixedTime, FreeTime
using ..Dynamics: FullDynamics, PartialDynamics, Stacked, Rows
using ..Objective: MayerTerm, LagrangeTerm, term_issues
using ..Constraints:
    BoxBlock, NonlinearBlock, BoxDeclaration, NonlinearDeclaration, AbstractConstraintBlock

export with_bounds, with_times
export remove_constraint!,
    update_constraint!,
    add_constraint,
    remove_constraint,
    update_constraint,
    rebuild,
    map_functions!

function _check_label(pre::PreModel, label::Symbol, context)
    haskey(pre.constraints, label) || throw(
        PreconditionError(
            "no constraint labelled :$label";
            suggestion=if isempty(pre.constraints)
                "no constraint is declared"
            else
                "known labels: " * join(":" .* string.(keys(pre.constraints)), ", ")
            end,
            context=context,
        ),
    )
    return nothing
end

"""
$(TYPEDSIGNATURES)

Remove the constraint `label` from the pre-model.
"""
function remove_constraint!(pre::PreModel, label::Symbol)
    _check_label(pre, label, "remove_constraint!")
    delete!(pre.constraints, label)
    delete!(pre.default_labels, label)
    return nothing
end

"""
$(TYPEDSIGNATURES)

Change the given fields (the keywords of `constraint!` accepted by its kind,
`accepted_keywords`: `lb`, `ub`, `f`, `rg`, `codim_f` for the built-in kinds) of the
constraint `label` in place, with the checks of `constraint!`. The kind, the label and
the position of the constraint are kept: to change the label or the kind, remove the
constraint and declare a new one. The bounds go with `rg`: a range of another length
needs bounds of that length. Giving `lb` (or `ub`) alone
keeps the other bound, unless that bound is infinite (a one-sided constraint), in which
case it follows the new dimension.
"""
function update_constraint!(pre::PreModel, label::Symbol; kw...)
    return _update_constraint!(pre, label, Constraints.untyped(values(kw)))
end
function _update_constraint!(pre::PreModel, label::Symbol, kw::NamedTuple)
    context = "update_constraint!(pre, :$label)"
    _check_label(pre, label, context)
    d = pre.constraints[label]
    kind = declaration_kind(d)
    Constraints._check_keywords(kind, keys(kw), context; label=false)
    old = Constraints.updated_keywords(d, keys(kw))
    new_kw = merge(Constraints.untyped(old), kw)
    # a one-sided bound left out follows the new dimension
    for (b, other) in ((:lb, :ub), (:ub, :lb))
        if haskey(kw, other) && !haskey(kw, b) && haskey(old, b) && all(isinf, old[b])
            new_kw = merge(new_kw, NamedTuple{(b,)}((nothing,)))
        end
    end
    new = try
        declare(kind, pre; Constraints.untyped(new_kw)...)
    catch e
        e isa Union{IncorrectArgument,NotImplemented} || rethrow()
        throw(Basics.amend(e; context))
    end
    PreModels._store!(pre.constraints, label, new)   # same key: position kept
    return nothing
end

"""
$(TYPEDSIGNATURES)

A new model: `f` applied to `PreModel(ocp)`, then built. Only the merges of boxes that
`ocp` does not have are reported by a warning. `ocp` is unchanged.

```julia
ocp2 = rebuild(ocp) do pre
    remove_constraint!(pre, :u_box)
end
```
"""
function rebuild(f, ocp::AbstractModel)
    pre = PreModel(ocp)
    f(pre)
    new = build(pre; warn=false)
    # the merges of `ocp` were left to its own build (which can be silent, `warn=false`)
    known = Models._merges(ocp)
    foreach(b -> Models._merge_warnings(b, pre, known), values(new.constraints))
    return new
end

"""
$(TYPEDSIGNATURES)

A new model with one more constraint of kind `kind` (keywords of `constraint!`).
"""
function add_constraint(ocp::AbstractModel, kind::Symbol; kw...)
    return rebuild(pre -> constraint!(pre, kind; kw...), ocp)
end

"""
$(TYPEDSIGNATURES)

A new model without the constraint `label`.
"""
function remove_constraint(ocp::AbstractModel, label::Symbol)
    return rebuild(pre -> remove_constraint!(pre, label), ocp)
end

"""
$(TYPEDSIGNATURES)

A new model with the constraint `label` updated (keywords of `update_constraint!`).
"""
function update_constraint(ocp::AbstractModel, label::Symbol; kw...)
    return rebuild(pre -> update_constraint!(pre, label; kw...), ocp)
end

"""
$(TYPEDSIGNATURES)

Replace each callback `f` of the pre-model (dynamics, objective terms, constraint
declarations) by `w(f)`, with `map_functions` on each of them. The arguments, the time
points and the abstract definition are kept. So is the time dependence, which is then
declared if the new callbacks do not show it. If a callback family has no method, the
`IncorrectArgument` is thrown before any change: reset the definition with
`OptimalControlModels.definition!` when the new callbacks no longer match it.
"""
function map_functions!(w, pre::PreModel)
    # all mapped first, then assigned: a family without a method leaves `pre` unchanged
    d, o = pre.dynamics, pre.objective   # read once: Union fields
    new_d = isnothing(d) ? d : map_functions(w, d)
    new_o = isnothing(o) ? o : map_functions(w, o)
    new_c = typeof(pre.constraints)(
        label => map_functions(w, c) for (label, c) in pre.constraints
    )
    td = time_dependence(pre)       # before: a new callback may say nothing of it
    pre.dynamics, pre.objective, pre.constraints = new_d, new_o, new_c
    # nothing to declare when the new callbacks say it too
    time_dependence(pre) === td || (pre.time_dependence = td)
    return nothing
end

"""
$(TYPEDSIGNATURES)

A new model with each callback `f` of `ocp` replaced by `w(f)`: `map_functions!` through
`rebuild`. `ocp` is unchanged.
"""
function Basics.map_functions(w::W, ocp::AbstractModel) where {W}
    # for a model made of the forms of the package (decided by its type), without a pre-model
    _has_known_forms(ocp) && follows_edits(ocp.definition) && return _map_functions(w, ocp)
    return rebuild(pre -> map_functions!(w, pre), ocp)
end

# ---------------------------------------------------------------------------------------
# The same problem with other numbers
#
# A model holds in its type all its structure (dimensions, kinds, number of rows, types of
# the functions). When only numbers change, the new model is made of the parts of the old
# one, without a pre-model: its type is known to the compiler, so that these functions
# compile with `juliac --trim=safe`. The checks are those of the setters and of `build`
# that the numbers can break.
# ---------------------------------------------------------------------------------------

# the model with some of its fields replaced, of the same type
@generated function _with_fields(ocp::M, new::NamedTuple{K}) where {M<:AbstractModel,K}
    args = [:(getfield($(n in K ? :new : :ocp), $(QuoteNode(n)))) for n in fieldnames(M)]
    return :(M($(args...)))
end

# `map` of Julia on a tuple of 32 elements or more gives values of an unknown type: these are
# unrolled whatever the length
@generated function _map(f::F, a::Tuple) where {F}
    return :(($((:(f(a[$i])) for i in 1:fieldcount(a))...),))
end
@generated function _zip(a::Tuple, b::Tuple)
    return :(($((:((a[$i], b[$i])) for i in 1:fieldcount(a))...),))
end
# calls `f(a[i], b[i])` for each i, unrolled whatever the length
@generated function _each(f::F, a::Tuple, b::Tuple) where {F}
    return :($((:(f(a[$i], b[$i])) for i in 1:fieldcount(a))...); nothing)
end

# a vector of numbers as a `Vector{T}`, finite when it was
function _converted(::Type{T}, v, what, ctx) where {T}
    w = Constraints._vector(v, what, ctx)
    u = convert(Vector{T}, w)
    for i in eachindex(w)
        isfinite(w[i]) &&
            !isfinite(u[i]) &&
            throw(
                IncorrectArgument(
                    "$what[$i] = $(w[i]) overflows $T, the type of the bounds of the model";
                    suggestion="give the bounds in this type, or use update_constraint",
                    context=ctx,
                ),
            )
    end
    return u
end

# the bounds of a declaration (of a type that is not known), as vectors of T
function _declared(::Type{T}, @nospecialize(d), which::Symbol, ctx)::Vector{T} where {T}
    v = getfield(d, which)
    v isa Vector{T} && return v
    v isa Vector{Float64} && return convert(Vector{T}, v)
    v isa Vector{Float32} && return convert(Vector{T}, v)
    return throw(
        PreconditionError(
            "a bound of this kind is not declared in $T, Float64 or Float32";
            suggestion="use update_constraint",
            context=ctx,
        ),
    )
end

"""
    with_bounds(ocp, label; lb, ub)

The model `ocp` with other bounds for the constraint `label`; a bound left out is kept. The
type of the model does not change: the bounds are converted to the type of those of the
model. To change the number of rows, the components or the function, use
`update_constraint`. `ocp` is unchanged.

```julia
ocp2 = with_bounds(ocp, :u_box; lb=-2, ub=2)
```
"""
function with_bounds(ocp::AbstractModel, label::Symbol; lb=nothing, ub=nothing)
    ctx = "with_bounds(ocp, :$label)"
    old = ocp.constraint_declarations
    if !haskey(old, label)
        known = join((":" * String(k) for k in keys(old)), ", ")
        throw(
            PreconditionError(
                "no constraint labelled :$label";
                suggestion=if isempty(old)
                    "no constraint is declared"
                else
                    "known labels: " * known
                end,
                context=ctx,
            ),
        )
    end
    _is_edited_here(ocp) || return _with_bounds_rebuilt(ocp, label, lb, ub, ctx)
    new = copy(old)
    blocks = map(b -> _with_bounds(b, label, lb, ub, old, new, ocp, ctx), ocp.constraints)
    new[label] === old[label] && return ocp         # the bounds it has
    definition = without_constraint(ocp.definition, label)
    return _with_fields(
        ocp, (; constraints=blocks, constraint_declarations=new, definition)
    )
end

# the same through a pre-model, with the bounds in the type of those of the model
function _with_bounds_rebuilt(ocp, label, lb, ub, ctx)
    kind = first(Models.constraint_rows(ocp, label))
    T = eltype(Constraints.lower_bounds(Models.constraint_block(ocp, kind)))
    kw = Pair{Symbol,Any}[]
    lb === nothing || push!(kw, :lb => _converted(T, lb, "lb", ctx))
    ub === nothing || push!(kw, :ub => _converted(T, ub, "ub", ctx))
    return isempty(kw) ? ocp : update_constraint(ocp, label; kw...)
end

# whether the fields of the model can be replaced one by one; otherwise it is built again
_is_edited_here(ocp) = has_plain_fields(ocp) && follows_edits(ocp.definition)

"""
    has_plain_fields(ocp)

Whether no field of a model of this type, other than the bounds and the times themselves,
depends on the bounds or on the times, and no check of its state does. Otherwise `with_bounds`
and `with_times` reopen the model and build it again: the default, for the model type of a
domain, which may compute some fields in `freeze`.
"""
has_plain_fields(ocp::AbstractModel) = ocp isa Model

"""
    has_plain_bounds(kind)

Whether the bounds of the constraints of this kind can be changed alone (`with_bounds`), and
whether they do not depend on the times (`with_times`, see `time_issues`): the declarations and
the blocks are those of the package, with no check of their own. Not so for a kind of an
extension, which may have some. The violation of one of these constraints is then computed
from its rows in the block (`computed_violation`).
"""
has_plain_bounds(::AbstractConstraintKind) = false
function has_plain_bounds(
    ::Union{
        Constraints.StateBox,
        Constraints.ControlBox,
        Constraints.VariableBox,
        Constraints.PathConstraint,
        Constraints.BoundaryConstraint,
    },
)
    return true
end

"""
    time_issues(block, times)

What `build` would say of the constraints of a block if the times of the model were those of
the registry `times`: a vector of `Issue`, empty when there is nothing to say, the block being
the same for all times. `nothing` when the block depends on the times: `with_times` then
reopens the model and builds it again. The default is an empty vector for a kind that
`has_plain_bounds`, and `nothing` otherwise.

**Domain interface** (hook).
"""
function time_issues(b::AbstractConstraintBlock, times::TimeRegistry)
    return has_plain_bounds(Constraints.block_kind(b)) ? Issue[] : nothing
end

# the block with the new bounds when it holds the label; the new declaration goes in `new`
function _with_bounds(b::AbstractConstraintBlock, label, lb, ub, old, new, ocp, ctx)
    label in Iterators.flatten(Constraints.row_labels(b)) || return b
    return _throw_no_plain_bounds(b, ctx)
end
@noinline function _throw_no_plain_bounds(b, ctx)
    return throw(
        NotImplemented(
            "with_bounds does not change the constraints of kind :$(String(Constraints.kind_symbol(Constraints.block_kind(b))::Symbol))";
            suggestion="use update_constraint",
            context=ctx,
        ),
    )
end

function _checked_bounds(::Type{T}, @nospecialize(d), lb, ub, n, ctx) where {T}
    l = lb === nothing ? _declared(T, d, :lb, ctx) : _converted(T, lb, "lb", ctx)
    u = ub === nothing ? _declared(T, d, :ub, ctx) : _converted(T, ub, "ub", ctx)
    l, u = Constraints.check_bounds(l, u, ctx)
    length(l) == n || throw(
        IncorrectArgument(
            "bounds of length $(length(l)) for $n rows";
            suggestion="give one bound per row",
            context=ctx,
        ),
    )
    return l, u
end
function _has_bounds(::Type{T}, @nospecialize(d), l, u, ctx) where {T}
    return isequal(_declared(T, d, :lb, ctx), l) && isequal(_declared(T, d, :ub, ctx), u)
end

function _with_bounds(
    b::BoxBlock{K,T,R}, label, lb, ub, old, new, ocp, ctx
) where {K<:Constraints.AbstractBoxKind,T,R}
    haskey(b.rows, label) || return b
    has_plain_bounds(b.kind) || return _throw_no_plain_bounds(b, ctx)
    r = b.rows[label]
    d = old[label]
    l, u = _checked_bounds(T, d, lb, ub, length(r), ctx)
    _has_bounds(T, d, l, u, ctx) && return b
    # the declaration keeps the way its components were given
    rg = getfield(d, :rg)
    if rg isa Nothing
        new[label] = BoxDeclaration{K,Nothing,T}(b.kind, rg, l, u)
    elseif rg isa UnitRange{Int}
        new[label] = BoxDeclaration{K,UnitRange{Int},T}(b.kind, rg, l, u)
    elseif rg isa StepRange{Int,Int}
        new[label] = BoxDeclaration{K,StepRange{Int,Int},T}(b.kind, rg, l, u)
    else
        new[label] = BoxDeclaration{K,Vector{Int},T}(b.kind, b.indices[r], l, u)
    end
    # the rows, from all the declarations of the block: several may bound one component
    lo, hi = fill(T(-Inf), length(b.lb)), fill(T(Inf), length(b.ub))
    for (other, rs) in b.rows
        ol = other === label ? l : _declared(T, old[other], :lb, ctx)
        ou = other === label ? u : _declared(T, old[other], :ub, ctx)
        for (j, i) in enumerate(rs)
            lo[i] = max(lo[i], ol[j])
            hi[i] = min(hi[i], ou[j])
        end
    end
    issues = Issue[]
    what = Constraints.box_argument(b.kind)
    for i in eachindex(lo)
        lo[i] > hi[i] || continue
        labels = join((":" * String(k) for k in b.labels[i]), ", ")
        place = _component(ocp, Val(what), b.indices[i]) * " of the " * String(what)
        push!(
            issues,
            Issue(
                "box constraints $labels on component $place have an empty intersection [$(lo[i]), $(hi[i])]";
                suggestion="relax the bounds of the constraints on this component",
                context="constraints",
            ),
        )
    end
    isempty(issues) || throw(InconsistentModel(issues))
    return BoxBlock{K,T,R}(b.kind, b.indices, lo, hi, b.labels, b.rows)
end
function _component(ocp, ::Val{what}, i) where {what}
    # an extension argument is not a field of the model
    a = what in (:state, :control, :variable) ? getfield(ocp, what) : argument(ocp, what)
    return String(components(a)[i])
end

function _with_bounds(
    b::NonlinearBlock{K,F,T,R}, label, lb, ub, old, new, ocp, ctx
) where {K,F,T,R}
    haskey(b.rows, label) || return b
    has_plain_bounds(b.kind) || return _throw_no_plain_bounds(b, ctx)
    r = b.rows[label]
    l, u = _checked_bounds(T, old[label], lb, ub, length(r), ctx)
    _has_bounds(T, old[label], l, u, ctx) && return b
    lo, hi = copy(b.lb), copy(b.ub)
    lo[r] = l
    hi[r] = u
    # the function of the label: the piece on its rows
    _each(b.f!.ranges, b.f!.fs) do rows, f
        first(rows) == first(r) || return nothing
        new[label] = NonlinearDeclaration{K,typeof(f),T}(b.kind, f, l, u)
        return nothing
    end
    return NonlinearBlock{K,F,T,R}(b.kind, b.f!, lo, hi, b.labels, b.rows)
end

"""
    follows_edits(definition)

Whether `without_constraint`, `without_end_times` and `without_items` have methods that
leave out of the definition what an edit of the numbers or of the functions makes obsolete.
Otherwise, as for the definition of an extension, the model is reopened and built again.
"""
follows_edits(d::AbstractDefinition) = d isa EmptyDefinition
"The definition without what it says of the constraint `label`, which has changed, of the same type."
without_constraint(d::EmptyDefinition, label::Symbol) = d
"The definition without what it says of the initial and final times, which have changed, of the same type."
without_end_times(d::EmptyDefinition) = d

"""
    with_times(ocp; t0, tf)

The model `ocp` with another fixed initial time, or final time, or both. A free time is a
component of the variable, and cannot be given here: use `time!` through `rebuild`. The
type of the model does not change: the values are converted to the type of the fixed times of
the model. `ocp` is unchanged.

```julia
ocp2 = with_times(ocp; tf=3)
```
"""
function with_times(ocp::AbstractModel; t0=nothing, tf=nothing)
    ctx = "with_times(ocp)"
    reg = ocp.times
    p0 = _with_value(reg.initial, t0, "t0", ctx)
    pf = _with_value(reg.final, tf, "tf", ctx)
    if p0 isa FixedTime && pf isa FixedTime
        p0.value < pf.value || throw(
            IncorrectArgument(
                "t0 = $(p0.value) must be smaller than tf = $(pf.value)";
                suggestion="give t0 < tf",
                context=ctx,
            ),
        )
        map(values(reg.interior)) do p
            p isa FixedTime &&
                !(p0.value ≤ p.value ≤ pf.value) &&
                throw(
                    IncorrectArgument(
                        "the interior time point $(p.name) = $(p.value) is outside [$(p0.value), $(pf.value)]";
                        suggestion="move it first, through rebuild",
                        context=ctx,
                    ),
                )
            return nothing
        end
    end
    (p0 == reg.initial && pf == reg.final) && return ocp
    times = TimeRegistry(p0, pf, reg.interior)
    # a kind of constraint other than those of the package may depend on the times
    found = map(b -> time_issues(b, times), values(ocp.constraints))
    if !_is_edited_here(ocp) || any(isnothing, found)
        return rebuild(pre -> (pre.times = times), ocp)
    end
    issues = Issue[]
    map(new -> append!(issues, new), found)
    isempty(issues) || throw(InconsistentModel(issues))
    return _with_fields(ocp, (; times, definition=without_end_times(ocp.definition)))
end
_with_value(p::FixedTime, ::Nothing, nm, ctx) = p
_with_value(p::FreeTime, ::Nothing, nm, ctx) = p
function _with_value(p::FreeTime, value, nm, ctx)
    return throw(
        PreconditionError(
            "$nm is free: it is the component $(p.index) of the variable";
            suggestion="use time! through rebuild to fix it",
            context=ctx,
        ),
    )
end
function _with_value(p::FixedTime{T}, value, nm, ctx) where {T}
    value isa Real || throw(
        IncorrectArgument(
            "$nm must be a real number";
            suggestion="give $nm as a real number",
            context=ctx,
        ),
    )
    isfinite(value) || throw(
        IncorrectArgument(
            "$nm must be finite";
            got="$nm = $value",
            suggestion="give a finite $nm",
            context=ctx,
        ),
    )
    return FixedTime{T}(p.name, PreModels._to_float(T, value, nm, ctx))
end

# a type given as `w` (`map_functions(Wrapper, ocp)`), as a function: the closures that hold
# it would lose it
struct Construct{W} <: Function end
(::Construct{W})(f::F) where {W,F} = W(f)
function Basics.map_functions(::Type{W}, ocp::AbstractModel) where {W}
    return map_functions(Construct{W}(), ocp)
end

# Whether the dynamics, the cost and the constraints are those of the package: the functions
# are then all in the type of the model.
_has_known_forms(::AbstractModel) = false
@generated function _has_known_forms(
    ::Model{TD,CD,VD,PD,TI,S,C,V,DY,D,O,CS}
) where {TD,CD,VD,PD,TI,S,C,V,DY,D,O,CS}
    boxes = Union{Constraints.StateBox,Constraints.ControlBox,Constraints.VariableBox}
    functions = Union{Constraints.PathConstraint,Constraints.BoundaryConstraint}
    terms = fieldtype(O, :terms)
    return DY <: Union{FullDynamics,PartialDynamics} &&
           all(T -> T <: Union{MayerTerm,LagrangeTerm}, fieldtypes(terms)) &&
           all(
               T -> T <: Union{BoxBlock{<:boxes},NonlinearBlock{<:functions}},
               fieldtypes(CS),
           )
end

# What `map_functions!` and `build` do, on the typed parts of the model: `w` is applied once to
# each function; the time dependence is kept; the statements whose function has changed are
# left out of the definition.
function _map_functions(
    w::W, ocp::Model{TD,CD,VD,PD,TI,S,C,V}
) where {W,TD,CD,VD,PD,TI,S,C,V}
    changed = Any[]                          # items of the definition
    decl, dyn = _mapped_dynamics(w, ocp.dynamics_declaration, ocp.dynamics, changed)
    obj = map_functions(w, ocp.objective)
    _each(obj.terms, ocp.objective.terms) do a, b
        _function(a) === _function(b) || push!(changed, (:objective,))
        return nothing
    end
    new = copy(ocp.constraint_declarations)
    blocks = map(b -> _mapped_block(w, b, new, changed), ocp.constraints)
    _check_functions(ocp, dyn, decl, obj, blocks)
    path = (
        _functions(dyn)...,
        _path_functions(obj.terms)...,
        _path_functions(values(blocks))...,
    )
    reads = _map(Basics.typed_reads_time, path)
    # the rule of `time_dependence(pre)`: a function that reads the time decides, then the
    # declaration, then the functions if they all say whether they read it. When it does not
    # give the time dependence of the model, this one is declared.
    reading = any(r -> r === true, reads)
    declared = ocp.declared_time_dependence
    found = if reading
        NonAutonomous
    elseif declared === nothing && all(!isnothing, reads)
        Autonomous
    else
        declared
    end
    found === TD || (declared = TD)
    def = isempty(changed) ? ocp.definition : without_items(ocp.definition, changed)
    # two calls, so that each has a type known to the compiler
    parts = (decl, dyn, obj, blocks, new, declared, def)
    reading && return _mapped_model(NonAutonomous, ocp, parts...)
    return _mapped_model(TD, ocp, parts...)
end

function _mapped_model(
    ::Type{TD},
    ocp::Model{<:Any,CD,VD,PD,TI,S,C,V},
    decl,
    dyn,
    obj,
    blocks,
    new,
    declared,
    def,
) where {TD,CD,VD,PD,TI,S,C,V}
    return Model{
        TD,
        CD,
        VD,
        PD,
        TI,
        S,
        C,
        V,
        typeof(decl),
        typeof(dyn),
        typeof(obj),
        typeof(blocks),
        typeof(def),
        typeof(ocp.extensions),
    }(
        ocp.time,
        ocp.times,
        ocp.state,
        ocp.control,
        ocp.variable,
        ocp.extensions,
        decl,
        dyn,
        obj,
        blocks,
        new,
        ocp.default_labels,
        declared,
        def,
    )
end

_function(t::MayerTerm) = t.g
_function(t::LagrangeTerm) = t.f0
_functions(s::Stacked) = s.fs
_functions(f::F) where {F} = (f,)      # a type parameter: a function is specialised
# the functions that may read the time
_path_functions(ts::Tuple{}) = ()
function _path_functions(ts::Tuple)
    return (_path_function(first(ts))..., _path_functions(Base.tail(ts))...)
end
_path_function(t::MayerTerm) = ()
_path_function(t::LagrangeTerm) = (t.f0,)
_path_function(b::BoxBlock) = ()
_path_function(b::NonlinearBlock) = Models.has_time(b.kind) ? b.f!.fs : ()

function _mapped_dynamics(w::W, d::FullDynamics, f::F, changed) where {W,F}
    g = w(f)
    g === f || push!(changed, (:dynamics,))
    return FullDynamics(g), g
end
function _mapped_dynamics(w::W, d::PartialDynamics, s::Stacked, changed) where {W}
    fs = _map(w, s.fs)
    decl = copy(d)                           # the pieces in the order of their declaration
    _each(s.ranges, _zip(s.fs, fs)) do rows, (f, g)
        g === f && return nothing
        for (i, p) in enumerate(decl.parts)
            first(p) == rows || continue
            decl.parts[i] = Pair{Rows,Any}(first(p), g)
            push!(changed, (:dynamics, first(p)))
        end
        return nothing
    end
    return decl, Stacked(s.ranges, fs)
end

_mapped_block(w::W, b::BoxBlock, new, changed) where {W} = b
function _mapped_block(w::W, b::NonlinearBlock{K,F,T,R}, new, changed) where {W,K,F,T,R}
    fs = _map(w, b.f!.fs)
    _each(b.f!.ranges, _zip(b.f!.fs, fs)) do rows, (f, g)
        g === f && return nothing
        label = only(b.labels[first(rows)])
        new[label] = NonlinearDeclaration{K,typeof(g),T}(b.kind, g, b.lb[rows], b.ub[rows])
        push!(changed, (:constraint, label))
        return nothing
    end
    s = Stacked(b.f!.ranges, fs)
    return NonlinearBlock{K,typeof(s),T,R}(b.kind, s, b.lb, b.ub, b.labels, b.rows)
end

# the checks of `validate` on the functions
function _check_functions(ocp, dyn::F, decl, obj, blocks) where {F}
    dims = (
        state=dimension(ocp.state),
        control=Models.control_dimension(ocp),
        variable=Models.variable_dimension(ocp),
    )
    issues = Issue[]
    map(t -> (append!(issues, term_issues(t, ocp.state)); nothing), obj.terms)
    reasons = String[]                       # once per statement: a cost can have two functions
    function check(f::F, rows) where {F}
        reason = Basics.typed_misfit(f, dims, ocp.state, rows)
        (reason === nothing || reason in reasons) && return nothing
        push!(reasons, reason)
        suggestion = "declare it again, with `replace`"
        push!(issues, Issue(reason; suggestion, context="statements"))
        return nothing
    end
    _map(f -> check(f, decl isa FullDynamics), _functions(dyn))
    map(t -> check(_function(t), false), obj.terms)
    map(
        b ->
            b isa NonlinearBlock ? (_map(f -> check(f, false), b.f!.fs); nothing) : nothing,
        values(blocks),
    )
    isempty(issues) || throw(InconsistentModel(issues))
    return nothing
end
"The definition without the statements of the `items`, which have changed, of the same type."
without_items(d::EmptyDefinition, items) = d

# Labels and kinds may be given as strings, as names and time points are.
function remove_constraint!(pre::PreModel, label::AbstractString)
    return remove_constraint!(pre, Constraints._label(label))
end
function update_constraint!(pre::PreModel, label::AbstractString; kw...)
    return update_constraint!(pre, Constraints._label(label); kw...)
end
function add_constraint(ocp::AbstractModel, kind::AbstractString; kw...)
    return add_constraint(ocp, Symbol(kind); kw...)
end
function remove_constraint(ocp::AbstractModel, label::AbstractString)
    return remove_constraint(ocp, Constraints._label(label))
end
function with_bounds(ocp::AbstractModel, label::AbstractString; kw...)
    return with_bounds(ocp, Constraints._label(label); kw...)
end
function update_constraint(ocp::AbstractModel, label::AbstractString; kw...)
    return update_constraint(ocp, Constraints._label(label); kw...)
end

end # module
