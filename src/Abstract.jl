"""
Abstract syntax: the macros `@def`, `@update` and `@update!`. The statements of a block are resolved against a
pre-model, then applied with the setters of the functional API only.
"""
module Abstract

using DocStringExtensions: TYPEDSIGNATURES
using Unicode: Unicode
using ..Basics
using ..Basics: Basics
using ..Arguments
using ..Times: interior_points, _ordered
using ..Dynamics
using ..PreModels
using ..Constraints
using ..Constraints: untyped
using ..Models
using ..Editing
using ..Syntax
using ..Syntax: statement_text, text
using ..Resolution
using ..Resolution: fail_resolution, _instant, meaning_of, time_variable_name
using ..Definitions:
    StatementDefinition,
    record!,
    record_times!,
    statement_times,
    time_names,
    symbols!,
    _time_names!,
    statement_records

export @def, @update, @update!

# ---------------------------------------------------------------------------------------
# Macros
# ---------------------------------------------------------------------------------------

"""
    @def begin
        statements
    end

The optimal control problem written in the block, as a `Model`.

```julia
ocp = @def begin
    t ∈ [0, 1], time
    x = (q, v) ∈ R², state
    u ∈ R, control
    x(0) == [-1, 0]
    x(1) == [0, 0]
    ẋ(t) == [v(t), u(t)]
    0.5∫(u(t)^2) → min
end
```

The block is translated into calls to the functional API. A statement that is not
understood is reported in a `ParsingError`, with all the others.
"""
macro def(e)
    return _code(GlobalRef(Abstract, :define), e, __module__, __source__)
end
macro def(args...)
    named = length(args) ≥ 2 && args[1] isa Symbol
    x = named ? "$(args[1]) = @def begin … end" : "@def begin … end"
    return _misuse("`@def` takes one block", "write `$x`", __source__)
end

# an error of OCM, thrown when the code is run, as those of the statements
function _misuse(reason, suggestion, source)
    context = string(source.file, ":", source.line)
    issue = Issue(reason; suggestion, context)
    return :(throw($(Basics.parsing_error([issue]))))
end

function _code(f, e, mod, source, args...)
    return esc(Expr(:call, f, args..., statement_code(e, mod, source)))
end

"""
    @update ocp statement
    @update ocp begin
        statements
    end

A new model: `ocp` with the statements applied. `ocp` is unchanged.

```julia
ocp2 = @update ocp begin
    u(t) ≤ 2, u_box, replace        # the constraint u_box is declared again
    start, remove                   # the constraint start is removed
    q(t) + v(t)^2 ≤ 1               # a new constraint
end
```

A statement adds something new. With the last word `replace`, it declares again something
that exists; a constraint is then found by its label. `label, remove` removes a constraint,
`u, remove` the control or the variable of this name. The names are those of the model.
"""
macro update(ocp, e)
    return _code(GlobalRef(Abstract, :update), e, __module__, __source__, ocp)
end
macro update(args...)
    reason = "`@update` takes a model, and a statement or a block"
    return _misuse(reason, "write `@update ocp begin … end`", __source__)
end

"""
    @update! pre statement
    @update! pre begin
        statements
    end

Apply the statements to the pre-model `pre`, as the setters do; see `@update` for `replace`
and `remove`. If a statement fails, `pre` is unchanged.

```julia
pre = PreModel()
@update! pre begin
    t ∈ [0, 1], time
    x ∈ R², state
    u ∈ R, control
end
@update! pre ẋ(t) == [x₂(t), u(t)]
@update! pre ∫(u(t)^2) → min
```
"""
macro update!(pre, e)
    return _code(GlobalRef(Abstract, :update!), e, __module__, __source__, pre)
end
macro update!(args...)
    reason = "`@update!` takes a pre-model, and a statement or a block"
    return _misuse(reason, "write `@update! pre begin … end`", __source__)
end

"The model defined by the statements."
function define(stmts::Vector{Statement})
    pre = apply!(PreModel(), stmts)
    # without any formula, `build` reports what is missing, not the time dependence
    isnothing(time_dependence(pre)) && time_dependence!(pre; autonomous=true)
    issues = validate(pre)
    isempty(issues) || throw(InconsistentModel(map(_in_statements, issues)))
    return build(pre)
end

# what is missing in a block is a statement, not a call
"The statement to add when the call to `setter` is missing, or `nothing`."
missing_statement(@nospecialize(setter::Val)) = nothing
missing_statement(::Val{:time!}) = "add `t ∈ [t0, tf], time`"
missing_statement(::Val{:state!}) = "add `x ∈ R^n, state`"
missing_statement(::Val{:dynamics!}) = "add `ẋ(t) == …`"
missing_statement(::Val{:objective!}) = "add `… → min`"

function _in_statements(i::Issue)
    suggestion = i.suggestion
    if isnothing(suggestion)
        # nothing to rewrite
    elseif startswith(suggestion, "add pieces with dynamics!")
        suggestion = "add `∂(x[i])(t) == …` for each of them"
    elseif startswith(suggestion, "call ")
        setter = Symbol(chopprefix(suggestion, "call "))
        suggestion = something(missing_statement(Val(setter)), suggestion)
    end
    return Issue(i.msg; suggestion, context=i.context)
end

"A new model, with the statements applied."
function update(ocp::AbstractModel, stmts::Vector{Statement})
    return rebuild(pre -> apply!(pre, stmts), ocp)
end
function update(x, stmts::Vector{Statement})
    return throw(
        IncorrectArgument(
            "`@update` applies to a model, not to a $(nameof(typeof(x)))";
            suggestion=if x isa PreModel
                "use `@update!`"
            else
                "pass a model built with `@def` or `build`"
            end,
            context="@update",
        ),
    )
end

"Apply the statements to the pre-model, or leave it unchanged when one of them fails."
function update!(pre::PreModel, stmts::Vector{Statement})
    new = apply!(copy(pre), stmts)
    for f in fieldnames(PreModel)
        setfield!(pre, f, getfield(new, f))
    end
    return nothing
end
function update!(x, stmts::Vector{Statement})
    return throw(
        IncorrectArgument(
            "`@update!` applies to a pre-model, not to a $(nameof(typeof(x)))";
            suggestion=if x isa AbstractModel
                "use `@update`, which returns a new model"
            else
                "pass a pre-model, for example `PreModel()`"
            end,
            context="@update!",
        ),
    )
end

# ---------------------------------------------------------------------------------------
# Application
# ---------------------------------------------------------------------------------------

# declarations come first: the other statements use their names
const ORDER = (:remove, :variable, :time, :state, :control, :part)
"The place in `ORDER` of the statements with another role, `nothing` for those that come last."
order(@nospecialize(role::Val)) = nothing
_order(s::Statement) = s.role in ORDER ? s.role : order(Val(s.role))

function _where(s::Statement)
    return string("`", statement_text(s.source), "`, ", s.line.file, ":", s.line.line)
end

"What was thrown by a statement."
struct Failure
    statement::Statement
    error::Any
end

function _issue(f::Failure)
    e = f.error
    return Issue(e.msg; suggestion=_suggestion(e), context=_where(f.statement))
end

# the setters suggest their keyword; in a block, it is a word
function _suggestion(e)
    isnothing(e.suggestion) && return nothing
    occursin(r"^call .*with replace=true", e.suggestion) || return e.suggestion
    return "to replace it, end the statement with `, replace`"
end

# One exception of a setter keeps its type; otherwise, everything is in a `ParsingError`.
function _throw(failures)
    sort!(failures; by=f -> f.statement.line.line, alg=MergeSort)
    if length(failures) == 1
        (; statement, error) = only(failures)
        if error isa Union{IncorrectArgument,PreconditionError,NotImplemented}
            context = join(filter(!isnothing, [error.context, _where(statement)]), ", in ")
            throw(Basics.amend(error; suggestion=_suggestion(error), context))
        end
    end
    return throw(Basics.parsing_error(map(_issue, failures)))
end

function _attempt(f, failures, s::Statement)
    try
        f()
    catch e
        e isa InterruptException && rethrow()
        if !(
            e isa
            Union{ResolutionFailure,IncorrectArgument,PreconditionError,NotImplemented}
        )
            # a value that a setter does not take
            e = ResolutionFailure("not accepted: $(Basics.error_text(e))", nothing)
        end
        push!(failures, Failure(s, e))
    end
    return nothing
end

"What a statement declared: the item, its formulas and what they use."
struct Declared
    item::Tuple
    formulas::Vector{Pair{Symbol,Any}}
    uses::Set{Symbol}
    undefined::Set{Symbol}
end
Declared(item) = Declared(item, Pair{Symbol,Any}[], Set{Symbol}(), Set{Symbol}())

"""
$(TYPEDSIGNATURES)

Apply the statements to the pre-model, and return it. All the failures are reported at
once; `pre` is then partly changed, so that the caller works on a copy.
"""
function apply!(pre::PreModel, stmts::Vector{Statement})
    failures = Failure[]
    declared = Tuple{Statement,Declared}[]
    for s in stmts
        s.role === :invalid && push!(failures, Failure(s, ResolutionFailure(s.parts...)))
    end
    failed = length(failures)
    known, made = _interior_names(pre), statement_times(pre.definition)
    kept = known
    replaced = Set{Symbol}(s.label for s in stmts if s.replace && !isnothing(s.label))
    for role in ORDER
        # after the removals: a new interval is not checked against the times that will not be
        # used, and their names are free
        if role === :variable
            _forget_times!(pre, made, replaced)
            kept = _interior_names(pre)
        end
        for s in stmts
            _order(s) === role || continue
            _attempt(() -> _apply!(declared, pre, s, NameTable(pre)), failures, s)
        end
    end
    _check_aliases!(failures, stmts, pre)
    # names are missing after a wrong declaration: the other statements would fail for it
    length(failures) == failed || _throw(failures)
    any(f -> _may_declare(f.statement), failures) && _throw(failures)
    given = _names_of_times(pre, stmts)
    tab = NameTable(pre, given)
    for s in stmts
        (s.role in (:invalid, :alias) || !isnothing(_order(s))) && continue
        _attempt(() -> _apply!(declared, pre, s, tab), failures, s)
    end
    # those of the same line in the order of the block
    sort!(failures; by=f -> findfirst(s -> s === f.statement, stmts))
    isempty(failures) || _throw(failures)
    items = Tuple[d.item for (_, d) in declared]
    for s in stmts
        _attempt(() -> check_applied(pre.state, pre, s, tab, items), failures, s)
    end
    isempty(failures) || _throw(failures)
    made = union(made, setdiff(_interior_names(pre), known))
    _forget_times!(pre, made, Set{Symbol}())
    name_times!(pre.state, pre, kept)
    _order_times!(pre, known, made)
    # a definition given with `definition!` no longer holds
    if !isempty(stmts) && !(pre.definition isa StatementDefinition)
        pre.definition = EmptyDefinition()
    end
    # recorded once the block is applied: the names have their final meaning
    tab = NameTable(pre, given)
    for (s, d) in declared
        record!(pre, s, d.item, d.formulas, d.uses, tab)
    end
    record_times!(pre, intersect(made, _interior_names(pre)))
    _warn_undefined(declared)
    return pre
end

"""
    check_applied(state, pre, s, tab, items)

Throws an error when the statement `s` contradicts what was declared before the block and still
holds; `items` is what the block declares. It is called once all the statements are applied,
before they are recorded.
"""
check_applied(@nospecialize(state), pre::PreModel, s::Statement, tab, items) = nothing

# the names of the interior times; their values change with the type of the interval
function _interior_names(pre::PreModel)
    reg = pre.times
    return isnothing(reg) ? String[] : String[name(p) for p in interior_points(reg)]
end

"""
    used_times(state, pre, replaced)

The names of the interior times that the constraints use, in the order of the constraints; the
constraints `replaced` are not counted.
"""
used_times(@nospecialize(state), pre::PreModel, replaced::Set{Symbol}) = String[]

"""
    name_times!(state, pre, kept)

Name the interior times that the block has declared, those that are not in `kept`, in the order of
the constraints instead of that of the statements.
"""
name_times!(@nospecialize(state), pre::PreModel, kept) = nothing

# remove the times, among those `made` by statements, that no constraint uses now
function _forget_times!(pre::PreModel, made, replaced::Set{Symbol})
    unused = setdiff(
        intersect(_interior_names(pre), made), used_times(pre.state, pre, replaced)
    )
    foreach(nm -> remove_time_point!(pre, nm), unused)
    return nothing
end

# The times keep their places, also when they were removed and declared again; those made by
# statements are in the order of the constraints, as if the problem were written in one block.
function _order_times!(pre::PreModel, known, made)
    reg = pre.times
    isnothing(reg) && return nothing
    reg = _ordered(reg, Symbol.(known))
    names = String[name(p) for p in interior_points(reg)]
    places = findall(in(made), names)
    used = used_times(pre.state, pre, Set{Symbol}())
    names[places] = intersect(used, names[places])
    pre.times = _ordered(reg, Symbol.(names))
    return nothing
end

# the names in the declaration of the time, in this block or in a previous one
function _names_of_times(pre::PreModel, stmts)
    out = Set{Symbol}()
    k = findlast(s -> s.role === :time, stmts)      # the last one holds
    isnothing(k) &&
        return time_names(statement_records(current_definition(pre.definition, pre)))
    foreach(p -> _time_names!(out, p.expr), stmts[k].parts)
    return out
end

# A name that is not one of the problem is one of the user, read when the function is
# called. It can be defined after the block; most often, it is a misspelling.
function _warn_undefined(declared)
    for (s, d) in declared, n in sort!(collect(d.undefined))
        @warn "`$n` is not a name of the problem, and is not defined" statement = _where(s)
    end
    return nothing
end

# An alias is replaced before the names are known: with a name of the problem, it would
# hide it everywhere (`tf = 2`, written for `tf == 2`).
function _check_aliases!(failures, stmts, pre::PreModel)
    tab = NameTable(pre)
    # `ẋ = …` is meant as the dynamics when nothing else is, or can be
    is_dynamics(s) =
        s.role === :invalid || (s.role === :equation && !isnothing(s.derivative))
    no_dynamics = !is_declared(pre, :dynamics) && !any(is_dynamics, stmts)
    for s in stmts
        s.role === :alias || continue
        if no_dynamics && _is_state(tab, Syntax.undotted(s.name))
            reason = "`=` defines an alias, and the dynamics is an equation"
            suggestion = "write `$(s.name)($(time_variable_name(tab))) == …`"
            push!(failures, Failure(s, ResolutionFailure(reason, suggestion)))
            continue
        end
        m = lookup(tab, s.name)
        isnothing(m) && continue
        what, i = m
        reason = "`$(s.name)` is $(described(Val(what), i)): an alias cannot have its name"
        suggestion = "an equation is written with `==`; otherwise, rename the alias"
        push!(failures, Failure(s, ResolutionFailure(reason, suggestion)))
    end
    return nothing
end

"What a name is, in a message."
described(::Val{what}, i) where {what} = i == 0 ? "the $what" : "a component of the $what"

_is_state(tab::NameTable, n) = meaning_of(tab, n) == (:state, 0)

function _apply!(declared, pre::PreModel, s::Statement, tab::NameTable)
    d = apply_statement!(Val(s.role), pre, s, tab)
    isnothing(d) || push!(declared, (s, d))         # nothing: something was removed
    return nothing
end

# a statement with an error of syntax that was meant as a declaration
function _may_declare(s::Statement)
    e = s.source
    e isa Expr || return false
    e.head === :(=) && e.args[1] isa Symbol && return true      # an alias
    e.head === :(=) && Syntax._has_role(e) && return true
    e.head in (:(=), :tuple) && return any(a -> _has_membership(a), e.args)
    return _has_membership(e)
end
_has_membership(e) = false
function _has_membership(e::Expr)
    e.head === :call && e.args[1] in (:∈, :in) && return true
    return e.head === :tuple && any(_has_membership, e.args)
end

"""
    apply_statement!(Val(role), pre, s, tab)

Apply the statement `s` of the given role to `pre`, whose names are in `tab`. Returns what
it `Declared`, or `nothing` when it removed something.
"""
function apply_statement! end

for (role, setter) in ((:variable, :variable!), (:state, :state!), (:control, :control!))
    @eval function apply_statement!(::Val{$(QuoteNode(role))}, pre, s::Statement, tab)
        n = constant(resolve(tab, s.parts[1]), "the dimension")
        n isa Integer || fail_resolution(
            "the dimension `$(text(s.parts[1].expr))` is `$(repr(n))`, not an integer"
        )
        comps = isempty(s.components) ? nothing : string.(s.components)
        $setter(pre, n, s.name, comps; replace=s.replace)
        return Declared(($(QuoteNode(role)),))
    end
end

function apply_statement!(::Val{:time}, pre::PreModel, s::Statement, tab::NameTable)
    t0, ind0 = time_bound(tab, resolve(tab, s.parts[1]))
    tf, indf = time_bound(tab, resolve(tab, s.parts[2]))
    time!(pre; t0, tf, ind0, indf, time_name=s.name, replace=s.replace)
    return Declared((:time,))
end

function apply_statement!(::Val{:remove}, pre::PreModel, s::Statement, tab::NameTable)
    what, i = meaning_of(tab, s.name)
    label = s.name in constraint_labels(pre)
    if label && what !== :none
        fail_resolution(
            "`$(s.name)` is both a label and a name of the $what";
            suggestion="use remove_constraint!, or the function that removes the $what",
        )
    elseif label
        remove_constraint!(pre, s.name)
    elseif what === :control && i == 0
        remove_control!(pre)
    elseif what === :variable && i == 0
        remove_variable!(pre)
    elseif what !== :none
        remove_name!(Val(what), pre, s.name, i)
    else
        remove_constraint!(pre, s.name)     # throws, with the known labels
    end
    return nothing
end

"Remove what the name `n` is, `(what, i)`; by default, it cannot be."
function remove_name!(@nospecialize(what::Val), pre::PreModel, n::Symbol, i::Int)
    return fail_resolution(
        "`$n` cannot be removed";
        suggestion="$(removable(pre.state)) can; the others are replaced",
    )
end

"What can be removed, for the messages. Depends on the type of the state."
removable(state) = "constraints, the control and the variable"

# --- dynamics --------------------------------------------------------------------------

_is_timed(r::Resolved) = :time in r.uses

resolved_formula(r::Resolved) = r.captured.expr

function _no_endpoint(r::Resolved, what)
    isdisjoint(r.uses, (:initial, :final)) ||
        fail_resolution("$what cannot contain the state at the initial or final time")
    :interior in r.uses &&
        fail_resolution("$what cannot contain the state at an interior time")
    return nothing
end

function apply_statement!(::Val{:equation}, pre::PreModel, s::Statement, tab::NameTable)
    return equation!(tab.state, pre, s, tab)
end

"""
    equation!(state, pre, s, tab)

Apply an equation, which is the dynamics or a constraint; returns what it declared.
"""
function equation!(@nospecialize(state), pre::PreModel, s::Statement, tab::NameTable)
    d = s.derivative
    # `q̇(0) == 0`: a dotted name that is one of the problem is not a derivative
    if !isnothing(d) && !(d.dotted && !isnothing(lookup(tab, s.parts[1].sites[1].name)))
        outside = is_outside(tab, d.target)
        ref = outside ? nothing : reference(tab, resolve(tab, d.target))
        if !isnothing(ref) && ref.what === :state
            return _dynamics!(pre, s, tab, ref)
        elseif !d.dotted || !isnothing(ref) || outside
            fail_resolution(
                "the left-hand side is not the derivative of the state, or of some of its components, at the current time";
                suggestion="write `∂(x)(t) == …`, with the names of the state and of the time",
            )
        end
    end
    if !isnothing(d) &&
        d.dotted &&
        isnothing(lookup(tab, d.target.sites[1].name)) &&
        _is_now(tab, d)
        x = d.target.sites[1].name
        fail_resolution("`$x` is not the state, nor one of its components")
    end
    check_derivatives(tab, s.parts[1], s.parts[2])
    left, right = resolve(tab, s.parts[1]), resolve(tab, s.parts[2])
    e, b = split_sides(tab, left, right, "==")
    v = resolved_bound(b, "the value")
    return statement_constraint!(pre, s, tab, e, v, v)
end

# `ẋ(t)` with `t` a variable outside the block
function is_outside(tab::NameTable, c::Captured)
    return any(c.sites) do s
        what, _ = meaning_of(tab, s.name)
        return what === :state &&
               s.kind in (:call, :member) &&
               _instant(tab, c, s) === :outside
    end
end

# derivatives written in a way that is not that of the syntax
function check_derivatives(tab::NameTable, left, right)
    t = time_variable_name(tab)
    for (c, side) in ((left, :left), (right, :right))
        e = c.expr
        x = _derived_state(tab, c)
        isnothing(x) && continue
        # `ẋ(t)` for the state, `∂(q)(t)` for a component
        d = _is_state(tab, x) ? Unicode.normalize("$x\u0307") : "∂($x)"
        form = "$d($t) == …"
        side === :right && fail_resolution(
            "the derivative `$(text(e))` is on the right";
            suggestion="write `$form`, with the derivative on the left",
        )
        fail_resolution(
            "`$(text(e))` is not how the dynamics is written"; suggestion="write `$form`"
        )
    end
    return nothing
end

# the state, or its component, derived in `ẋ`, `ẋ(t)`, `ẍ(t)`, `x'(t)`, `∂x(t)`,
# unless the user has a value with this name
function _derived_state(tab::NameTable, c)
    e = c.expr
    f = e isa Expr && e.head === :call && length(e.args) == 2 ? e.args[1] : e
    x = if f isa Symbol
        f in c.undefined && isnothing(lookup(tab, f)) ? Syntax.underived(f) : nothing
    elseif f isa Expr && f.head === Symbol("'") && f !== e
        f.args[1]
    end
    x isa Symbol || return nothing
    return meaning_of(tab, x)[1] === :state ? x : nothing
end

_is_now(tab, d::Derivative) = meaning_of(tab, d.target.sites[1].arg)[1] === :time

function _dynamics!(pre::PreModel, s::Statement, tab::NameTable, ref)
    isnothing(s.label) || fail_resolution(
        "the dynamics cannot have a label"; suggestion="remove `$(s.label)`"
    )
    r = resolve(tab, s.parts[2])
    _no_endpoint(r, "the dynamics")
    _check_length(r, tab, reference_length(ref), "the state, or its rows on the left,")
    f! = PathFunction(r, statement_text(s.source))
    if isnothing(ref.rg)
        dynamics!(pre, f!; replace=s.replace)
        item = (:dynamics,)
    else
        dynamics!(pre, ref.rg, f!; replace=s.replace)
        item = (:dynamics, Dynamics._rows(ref.rg))
    end
    return Declared(item, [:f => resolved_formula(r)], r.uses, r.undefined)
end

# the number of values, when the expression shows it
function _shown_length(r::Resolved, tab)
    r.captured.literal && return length(r.captured.expr.args)
    r.captured.expr isa Number && return 1
    ref = reference(tab, r)
    return isnothing(ref) ? nothing : reference_length(ref)
end
# a cost whose expression shows that it is a vector, as `x(1)` with a state of dimension 2
function _check_scalar(r::Resolved, tab)
    ref = reference(tab, r)
    isnothing(ref) && return nothing
    rgs = ref.rg isa Tuple ? ref.rg : (ref.rg,)
    (isnothing(ref.rg) ? ref.n == 1 : all(i -> i isa Integer, rgs)) && return nothing
    n = reference_length(ref)
    return fail_resolution(
        "the cost `$(text(r.captured.expr))` is not a scalar: it has length $n";
        suggestion="a cost is a number, as one component or `sum(abs2, …)`",
    )
end
function _check_length(r, tab, n, what)
    m = _shown_length(r, tab)
    isnothing(m) ||
        m == n ||
        fail_resolution("`$(text(r.captured.expr))` has length $m, and $what length $n")
    return nothing
end

# --- cost ------------------------------------------------------------------------------

function apply_statement!(::Val{:objective}, pre::PreModel, s::Statement, tab::NameTable)
    mayer, lagrange, factors... = s.parts
    txt = statement_text(s.source)
    for c in factors
        r = resolve(tab, c)
        r.uses ⊆ (:variable,) || fail_resolution(
            "the factor `$(text(c.expr))` of an integral is not constant";
            suggestion="a factor contains constants and the variable only: move it inside the integral",
        )
    end
    for c in (mayer, lagrange)
        isnothing(c) ||
            !c.literal ||
            fail_resolution("the cost `$(text(c.expr))` is not a scalar")
    end
    formulas = Pair{Symbol,Any}[]
    uses, undefined = Set{Symbol}(), Set{Symbol}()
    kw = Dict{Symbol,Any}()
    if !isnothing(mayer)
        r = resolve(tab, mayer)
        is_of_problem(r) || _check_constant_cost(mayer, r)
        :interior in r.uses && fail_resolution(
            "`$(text(mayer.expr))` contains the state at an interior time";
            suggestion="a cost contains the state at the initial and final times, or in an integral",
        )
        isdisjoint(r.uses, (:time, :state, :control)) || fail_resolution(
            "`$(text(mayer.expr))` depends on the current time, outside an integral";
            suggestion="write `∫(…)`, or the state at the initial or final time",
        )
        _check_scalar(r, tab)
        kw[:mayer] = endpoint_cost(tab.state, tab, r, txt)
        push!(formulas, :mayer => resolved_formula(r))
        union!(uses, r.uses)
        union!(undefined, r.undefined)
    end
    if !isnothing(lagrange)
        r = resolve(tab, lagrange)
        _no_endpoint(r, "an integral")
        _check_scalar(r, tab)
        keyword, f0 = integral_cost(tab.state, tab, r, txt)
        kw[keyword] = f0
        push!(formulas, keyword => resolved_formula(r))
        union!(uses, r.uses)
        union!(undefined, r.undefined)
    end
    objective!(pre, s.name; kw..., replace=s.replace)
    return Declared((:objective,), formulas, uses, undefined)
end

# a cost, or its part outside the integral, that reads nothing of the problem: often the name
# of a free final time, left undeclared and defined by chance outside the block
function _check_constant_cost(c, r)
    names = setdiff(Syntax.free_names(c.expr), Syntax.RESERVED)
    all(Base.isoperator, names) && return nothing       # a literal, or a value `$a`
    s = text(c.expr)
    c.expr isa Symbol ||
        _check_defined(r; before="the cost `$s` contains no name of the problem, and ")
    name, value = c.expr isa Symbol ? (s, "\$$s") : ("tf", "\$($s)")
    return fail_resolution(
        "the cost `$s` contains no name of the problem";
        suggestion="for a free final time, declare `$name ∈ R, variable`; for a constant, write `$value`",
    )
end

"The function of the cost made from an expression outside an integral."
function endpoint_cost(@nospecialize(state), tab::NameTable, r::Resolved, txt)
    return EndpointValue(r, txt)
end
"The function made from an integrand, after the keyword of `objective!` that takes it."
function integral_cost(@nospecialize(state), tab::NameTable, r::Resolved, txt)
    return (:lagrange, PathValue(r, txt))
end

# --- constraints -----------------------------------------------------------------------

# the constraint `a - b op 0` to write instead of `a op b`
function _difference(tab::NameTable, a::Resolved, b::Resolved, op)
    uses = union(a.uses, b.uses)
    isdisjoint(uses, (:initial, :final, :interior)) ||
        isdisjoint(uses, (:time, :state, :control)) ||
        return nothing
    y = b.captured.expr
    # no parentheses only when nothing in `b` can bind less than the minus sign
    simple =
        !(y isa Expr) ||
        y.head === :ref ||
        (y.head === :call && (y.args[1] in (:*, :/, :^) || !Base.isoperator(y.args[1])))
    s = text(y)
    ns = filter(!isnothing, [_shown_length(a, tab), _shown_length(b, tab)])
    n = isempty(ns) ? 1 : maximum(ns)
    zero = n == 1 ? "0" : "zeros($n)"
    return string(text(a.captured.expr), " - ", simple ? s : "($s)", " $op ", zero)
end

# throws when `a op b` reads the time, and neither the state nor the control: no other way to
# write it is a constraint, unless the state takes it (`takes_time`)
function _check_timed(tab::NameTable, a::Resolved, b::Resolved, op)
    uses = union(a.uses, b.uses)
    :time in uses && isdisjoint(uses, (:state, :control, :initial, :final, :interior)) ||
        return nothing
    any(r -> takes_time(tab.state, r), (a, b)) && return nothing
    x, y = a.captured.expr, b.captured.expr
    return _time_only(tab, "$(text(x)) $op $(text(y))", uses, Expr(:tuple, x, y))
end

# a wrong name is often the state: it comes before what the constraint depends on
function _check_defined(rs::Resolved...; before="")
    for r in rs, n in r.undefined
        fail_resolution("$(before)`$n` is not defined"; suggestion="check the name `$n`")
    end
    return nothing
end

function _time_only(tab::NameTable, txt, uses, e)
    on = :variable in uses ? "the time and on the variable" : "the time"
    return fail_resolution(
        "`$txt` depends on $on only, not on the state nor on the control";
        suggestion=_hidden(tab, e),
    )
end

# the side with the problem, and the constant one
function split_sides(tab::NameTable, a::Resolved, b::Resolved, op)
    if is_of_problem(a) && is_of_problem(b)
        _check_defined(a, b; before="both sides depend on the problem, and ")
        _check_timed(tab, a, b, op)
        x = _difference(tab, a, b, op)
        fail_resolution(
            "both sides depend on the problem";
            suggestion=isnothing(x) ? _MIXED : "write `$x`",
        )
    end
    is_of_problem(a) && return a, b
    is_of_problem(b) && return b, a
    _check_defined(a, b; before="no name of the problem in this constraint, and ")
    return fail_resolution("no name of the problem in this constraint")
end
const _MIXED = "a constraint cannot relate the current time to the initial or final time"

function apply_statement!(::Val{:inequality}, pre::PreModel, s::Statement, tab::NameTable)
    rs = map(c -> resolve(tab, c), s.parts)
    if length(rs) == 3
        lower, e, upper = rs
        if !is_of_problem(e)
            none = "no name of the problem in `$(text(e.captured.expr))`"
            _check_defined(e; before="$none, and ")
            fail_resolution(none)
        end
        halves = ((lower, e), (e, upper))
        if is_of_problem(lower) || is_of_problem(upper)
            _check_defined(lower, e, upper; before="a bound depends on the problem, and ")
            # two constraints are suggested below: both must be possible; the one whose bound is
            # of the problem comes first
            for (a, b) in (is_of_problem(lower) ? halves : reverse(halves))
                _check_timed(tab, a, b, "≤")
            end
        end
        for (b, side) in ((lower, "lower"), (upper, "upper"))
            is_of_problem(b) || continue
            x, y = side == "lower" ? (b, e) : (e, b)
            possible = all(h -> !isnothing(_difference(tab, h..., "≤")), halves)
            fail_resolution(
                "the $side bound `$(text(b.captured.expr))` depends on the problem";
                suggestion=if possible
                    "write two constraints, one of them `$(_difference(tab, x, y, "≤"))`"
                else
                    _MIXED
                end,
            )
        end
        return statement_constraint!(
            pre,
            s,
            tab,
            e,
            resolved_bound(lower, "the lower bound"),
            resolved_bound(upper, "the upper bound"),
        )
    end
    a, b = rs
    e, c = split_sides(tab, a, b, "≤")
    v = resolved_bound(c, "the bound")
    return if e === a
        statement_constraint!(pre, s, tab, e, nothing, v)
    else
        statement_constraint!(pre, s, tab, e, v, nothing)
    end
end

function resolved_bound(r::Resolved, what)
    v = constant(r, what)
    (v isa Real || (v isa AbstractVector && all(a -> a isa Real, v))) || fail_resolution(
        "$what `$(text(r.captured.expr))` is a `$(typeof(v))`, not a number nor a vector of numbers",
    )
    return v
end

const BOXES = (:state, :control, :variable)

function statement_constraint!(
    pre::PreModel, s::Statement, tab::NameTable, e::Resolved, lb, ub
)
    ref = reference(tab, e)
    check_constraint(tab.state, s, e, ref)
    n = _shown_length(e, tab)
    for b in (lb, ub)
        (isnothing(n) || isnothing(b)) && continue
        length(b) == n || fail_resolution(
            "`$(text(e.captured.expr))` has length $n, and a bound has length $(length(b))";
            suggestion="give one bound per component",
        )
    end
    endpoint = !isdisjoint(e.uses, (:initial, :final, :interior))
    path = !isdisjoint(e.uses, (:state, :control))
    kind, kw = if !isnothing(ref) && ref.what in BOXES
        ref.what, (; rg=ref.rg, lb, ub)
    elseif endpoint && (path || _is_timed(e))
        fail_resolution(
            "`$(text(e.captured.expr))` mixes the current time with the initial or final time";
            suggestion="write two constraints",
        )
    elseif path || !_is_timed(e) || takes_time(tab.state, e)
        nonlinear_constraint!(tab.state, pre, s, tab, e, lb, ub)
    else
        _check_defined(e)
        _time_only(tab, text(e.captured.expr), e.uses, e.captured.expr)
    end
    label = declare_statement!(pre, s, kind, kw)
    return Declared((:constraint, label), [:f => resolved_formula(e)], e.uses, e.undefined)
end

"Throws when the expression `e`, the reference `ref` or `nothing`, cannot be constrained by `s`."
check_constraint(@nospecialize(state), s::Statement, e::Resolved, ref) = nothing

"""
    takes_time(state, e)

Whether an expression that reads the time, and neither the state nor the control, can be
constrained. Also called with each side of `a ≤ b`, which can be one when either side is: a side
may not read the time.
"""
takes_time(@nospecialize(state), e::Resolved) = false

"The kind of a nonlinear constraint on the expression `e`, and the keywords of `constraint!`."
function nonlinear_constraint!(
    @nospecialize(state), pre, s::Statement, tab, e::Resolved, lb, ub
)
    txt = statement_text(s.source)
    isdisjoint(e.uses, (:state, :control)) ||
        return :path, (; f=PathFunction(e, txt), lb, ub)
    return :boundary, (; f=EndpointFunction(e, txt), lb, ub)
end

# a local name with the name of a state or of a control: `sum(q(t) for q in 1:2)`
function _hidden(tab::NameTable, e)
    for n in sort!(collect(symbols!(Set{Symbol}(), e)))
        meaning_of(tab, n)[1] in (:state, :control) &&
            return "`$n` is a local name here, not the one of the problem: rename it"
    end
    return nothing
end

# returns the label; not specialised on `kw`, which holds a function of its own for each statement
function declare_statement!(
    pre::PreModel, s::Statement, kind::Symbol, @nospecialize(kw::NamedTuple)
)
    s.replace && return _redeclare!(pre, s, kind, kw)
    return Constraints._constraint!(pre, kind, s.label, untyped(kw))
end

function _redeclare!(
    pre::PreModel, s::Statement, kind::Symbol, @nospecialize(kw::NamedTuple)
)
    l = s.label
    isnothing(l) && fail_resolution(
        "the constraint to replace is given by its label";
        suggestion="write `…, label, replace`",
    )
    old = constraint(pre, l)
    if !isnothing(old) && kind_symbol(declaration_kind(old)) !== kind
        remove_constraint!(pre, l)
        Constraints._constraint!(pre, kind, l, untyped(kw))
    else
        Editing._update_constraint!(pre, l, untyped(kw))       # the position is kept
    end
    return l
end

end # module
