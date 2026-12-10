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
using ..Models
using ..Basics: Basics, map_functions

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
        e isa IncorrectArgument || rethrow()
        throw(IncorrectArgument(e.reason; suggestion=e.suggestion, context=context))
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
`IncorrectArgument` is thrown before any change: reset the definition with `definition!`
when the new callbacks no longer match it.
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
Basics.map_functions(w, ocp::AbstractModel) = rebuild(pre -> map_functions!(w, pre), ocp)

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
function update_constraint(ocp::AbstractModel, label::AbstractString; kw...)
    return update_constraint(ocp, Constraints._label(label); kw...)
end

end # module
