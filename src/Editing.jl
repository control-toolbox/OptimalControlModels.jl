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
            suggestion="known labels: " * join(":" .* string.(keys(pre.constraints)), ", "),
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

# Keywords of a declaration, as given to `constraint!`.

"""
$(TYPEDSIGNATURES)

Change the given fields (`lb`, `ub`, `f`, `rg`, or the keywords of an extension kind)
of the constraint `label` in place,
with the checks of `constraint!`. The kind, the label and the position of the
constraint are kept. Giving `lb` (or `ub`) alone keeps the other bound.
"""
function update_constraint!(pre::PreModel, label::Symbol; kw...)
    _check_label(pre, label, "update_constraint!")
    d = pre.constraints[label]
    old = declaration_keywords(d)
    for k in keys(kw)
        k in keys(old) || throw(
            IncorrectArgument(
                "unknown keyword $k";
                suggestion="use one of " * join(string.(keys(old)), ", "),
                context="update_constraint!",
            ),
        )
    end
    new_kw = merge(old, values(kw))
    pre.constraints[label] = declare(d.kind, pre; new_kw...)   # same key: position kept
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
