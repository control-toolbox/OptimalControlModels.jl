"""
Editing operations: on a pre-model, remove or update a constraint; on a built model,
return a new model with a constraint added, removed or updated, or with any edit
(`rebuild`).
"""
module Editing

using DocStringExtensions
using ..Basics
using ..PreModels
using ..Constraints
using ..Models

export remove_constraint!, update_constraint!, add_constraint, remove_constraint,
    update_constraint, rebuild

function _check_label(pre::PreModel, label::Symbol, context)
    haskey(pre.constraints, label) || throw(
        PreconditionError(
            "no constraint labelled :$label";
            suggestion=isempty(pre.constraints) ? "no constraint is declared" :
                       "known labels: " * join(":" .* string.(keys(pre.constraints)), ", "),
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
    return nothing
end

"""
$(TYPEDSIGNATURES)

Change the given fields (`lb`, `ub`, `f`, `rg`, `codim_f`, or the keywords of an
extension kind) of the constraint `label` in place, with the checks of `constraint!`. The
kind, the label and the position of the constraint are kept. Giving `lb` (or `ub`) alone
keeps the other bound, unless that bound is infinite (a one-sided constraint), in which
case it follows the new dimension.
"""
function update_constraint!(pre::PreModel, label::Symbol; kw...)
    context = "update_constraint!(pre, :$label)"
    _check_label(pre, label, context)
    d = pre.constraints[label]
    old = declaration_keywords(d)
    for k in keys(kw)
        k in keys(old) || k === :codim_f || throw(
            IncorrectArgument(
                "unknown keyword $k";
                suggestion="use one of " * join(string.((keys(old)..., :codim_f)), ", "),
                context=context,
            ),
        )
    end
    new_kw = merge(old, values(kw))
    # a one-sided bound left out follows the new dimension
    for (b, other) in ((:lb, :ub), (:ub, :lb))
        if haskey(kw, other) && !haskey(kw, b) && haskey(old, b) && all(isinf, old[b])
            new_kw = merge(new_kw, NamedTuple{(b,)}((nothing,)))
        end
    end
    new = try
        declare(declaration_kind(d), pre; new_kw...)
    catch e
        e isa IncorrectArgument || rethrow()
        throw(IncorrectArgument(e.reason; suggestion=e.suggestion, context=context))
    end
    pre.constraints[label] = new   # same key: position kept
    return nothing
end

"""
$(TYPEDSIGNATURES)

A new model: `f` applied to `PreModel(ocp)`, then built. `ocp` is unchanged.

```julia
ocp2 = rebuild(ocp) do pre
    remove_constraint!(pre, :u_box)
end
```
"""
function rebuild(f, ocp::Model)
    pre = PreModel(ocp)
    f(pre)
    return build(pre)
end

"""
$(TYPEDSIGNATURES)

A new model with one more constraint of kind `kind` (keywords of `constraint!`).
"""
add_constraint(ocp::Model, kind::Symbol; kw...) = rebuild(pre -> constraint!(pre, kind; kw...), ocp)

"""
$(TYPEDSIGNATURES)

A new model without the constraint `label`.
"""
remove_constraint(ocp::Model, label::Symbol) = rebuild(pre -> remove_constraint!(pre, label), ocp)

"""
$(TYPEDSIGNATURES)

A new model with the constraint `label` updated (keywords of `update_constraint!`).
"""
update_constraint(ocp::Model, label::Symbol; kw...) = rebuild(pre -> update_constraint!(pre, label; kw...), ocp)

end # module
