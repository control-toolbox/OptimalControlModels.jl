"""
Abstract syntax: the macro `@def`. The statements of a block are resolved against a
pre-model, then applied with the setters of the functional API only.
"""
module Abstract

using DocStringExtensions
using ..Basics
using ..Arguments
using ..PreModels
using ..Constraints
using ..Models
using ..Editing
using ..Syntax
using ..Syntax: statement_text, text
using ..Resolution
using ..Resolution: _fail

export @def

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

function _code(f, e, mod, source, args...)
    return esc(Expr(:call, f, args..., statement_code(e, mod, source)))
end

"The model defined by the statements."
define(stmts::Vector{Statement}) = build(apply!(PreModel(), stmts))

# ---------------------------------------------------------------------------------------
# Application
# ---------------------------------------------------------------------------------------

# declarations come first: the other statements use their names
const ORDER = (:remove, :variable, :time, :state, :control)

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
    return Issue(e.reason; suggestion=e.suggestion, context=_where(f.statement))
end

# One exception of a setter keeps its type; otherwise, everything is in a `ParsingError`.
function _throw(failures)
    sort!(failures; by=f -> f.statement.line.line, alg=MergeSort)
    if length(failures) == 1
        (; statement, error) = only(failures)
        if error isa Union{IncorrectArgument,PreconditionError}
            context = string(error.context, ", in ", _where(statement))
            throw(typeof(error)(error.reason, error.suggestion, context))
        end
    end
    return throw(ParsingError(map(_issue, failures)))
end

function _attempt(f, failures, s::Statement)
    try
        f()
    catch e
        e isa Union{ResolutionFailure,IncorrectArgument,PreconditionError} || rethrow()
        push!(failures, Failure(s, e))
    end
    return nothing
end

"""
$(TYPEDSIGNATURES)

Apply the statements to the pre-model, and return it. All the failures are reported at
once; `pre` is then partly changed, so that the caller works on a copy.
"""
function apply!(pre::PreModel, stmts::Vector{Statement})
    failures = Failure[]
    for s in stmts
        s.role === :invalid && push!(failures, Failure(s, ResolutionFailure(s.parts...)))
    end
    failed = length(failures)
    for role in ORDER, s in stmts
        s.role === role || continue
        _attempt(() -> apply_statement!(Val(role), pre, s, NameTable(pre)), failures, s)
    end
    # names are missing after a wrong declaration: the other statements would fail for it
    length(failures) == failed || _throw(failures)
    any(f -> _may_declare(f.statement), failures) && _throw(failures)
    tab = NameTable(pre)
    timed = false
    for s in stmts
        (s.role === :invalid || s.role in ORDER) && continue
        _attempt(failures, s) do
            return timed |= apply_statement!(Val(s.role), pre, s, tab)
        end
    end
    isempty(failures) || _throw(failures)
    time_dependence!(pre; autonomous=(!timed), replace=true)
    return pre
end

# a statement with an error of syntax that was meant as a declaration
function _may_declare(s::Statement)
    e = s.source
    e isa Expr || return false
    e.head === :(=) && e.args[1] isa Symbol && return true      # an alias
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

Apply the statement `s` of the given role to `pre`, whose names are in `tab`. For a
formula, returns whether it depends on the time explicitly.
"""
function apply_statement! end

for (role, setter) in ((:variable, :variable!), (:state, :state!), (:control, :control!))
    @eval function apply_statement!(::Val{$(QuoteNode(role))}, pre, s::Statement, tab)
        n = constant(resolve(tab, s.parts[1]), "the dimension")
        comps = isempty(s.components) ? nothing : string.(s.components)
        return $setter(pre, n, s.name, comps; replace=s.replace)
    end
end

function apply_statement!(::Val{:time}, pre::PreModel, s::Statement, tab::NameTable)
    t0, ind0 = time_bound(tab, resolve(tab, s.parts[1]))
    tf, indf = time_bound(tab, resolve(tab, s.parts[2]))
    return time!(pre; t0, tf, ind0, indf, time_name=s.name, replace=s.replace)
end

function apply_statement!(::Val{:remove}, pre::PreModel, s::Statement, tab::NameTable)
    what, i = get(tab.names, s.name, (:none, 0))
    label = s.name in constraint_labels(pre)
    if label && what !== :none
        _fail(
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
        _fail(
            "`$(s.name)` cannot be removed";
            suggestion="constraints, the control and the variable can; the others are replaced",
        )
    else
        remove_constraint!(pre, s.name)     # throws, with the known labels
    end
    return nothing
end

# --- dynamics --------------------------------------------------------------------------

_is_timed(r::Resolved) = :time in r.uses

function _no_endpoint(r::Resolved, what)
    isdisjoint(r.uses, (:initial, :final)) ||
        _fail("$what cannot contain the state at the initial or final time")
    return nothing
end

function apply_statement!(::Val{:equation}, pre::PreModel, s::Statement, tab::NameTable)
    d = s.derivative
    # `q̇(0) == 0`: a dotted name that is one of the problem is not a derivative
    if !isnothing(d) && !(d.dotted && haskey(tab.names, s.parts[1].sites[1].name))
        ref = reference(tab, resolve(tab, d.target))
        if !isnothing(ref) && ref.what === :state
            return _dynamics!(pre, s, tab, ref)
        elseif !d.dotted || !isnothing(ref)
            _fail(
                "the left-hand side is not the derivative of the state, or of some of its components, at the current time";
                suggestion="write `∂(x)(t) == …`, with the names of the state and of the time",
            )
        end
    end
    if !isnothing(d) &&
        d.dotted &&
        !haskey(tab.names, d.target.sites[1].name) &&
        _is_now(tab, d)
        x = d.target.sites[1].name
        _fail("`$x` is not the state, nor one of its components")
    end
    left, right = resolve(tab, s.parts[1]), resolve(tab, s.parts[2])
    e, b = _sides(
        left, right, "$(text(left.captured.expr)) - ($(text(right.captured.expr))) == 0"
    )
    v = constant(b, "the value")
    return _constraint!(pre, s, tab, e, v, v)
end

_is_now(tab, d::Derivative) = get(tab.names, d.target.sites[1].arg, (:none, 0))[1] === :time

function _dynamics!(pre::PreModel, s::Statement, tab::NameTable, ref)
    isnothing(s.label) ||
        _fail("the dynamics cannot have a label"; suggestion="remove `$(s.label)`")
    r = resolve(tab, s.parts[2])
    _no_endpoint(r, "the dynamics")
    _check_length(r, tab, reference_length(ref), "the state, or its rows on the left,")
    f! = PathFunction(r, statement_text(s.source))
    if isnothing(ref.rg)
        dynamics!(pre, f!; replace=s.replace)
    else
        dynamics!(pre, ref.rg, f!; replace=s.replace)
    end
    return _is_timed(r)
end

# the number of values, when the expression shows it
function _shown_length(r::Resolved, tab)
    r.captured.literal && return length(r.captured.expr.args)
    ref = reference(tab, r)
    return isnothing(ref) ? nothing : reference_length(ref)
end
function _check_length(r, tab, n, what)
    m = _shown_length(r, tab)
    isnothing(m) ||
        m == n ||
        _fail("`$(text(r.captured.expr))` has length $m, and $what length $n")
    return nothing
end

# --- cost ------------------------------------------------------------------------------

function apply_statement!(::Val{:objective}, pre::PreModel, s::Statement, tab::NameTable)
    mayer, lagrange, factors... = s.parts
    txt = statement_text(s.source)
    for c in factors
        r = resolve(tab, c)
        r.uses ⊆ (:variable,) || _fail(
            "the factor `$(text(c.expr))` of an integral is not constant";
            suggestion="a factor contains constants and the variable only: move it inside the integral",
        )
    end
    for c in (mayer, lagrange)
        isnothing(c) || !c.literal || _fail("the cost `$(text(c.expr))` is not a scalar")
    end
    timed = false
    g = f0 = nothing
    if !isnothing(mayer)
        r = resolve(tab, mayer)
        isdisjoint(r.uses, (:time, :state, :control)) || _fail(
            "`$(text(mayer.expr))` depends on the current time, outside an integral";
            suggestion="write `∫(…)`, or the state at the initial or final time",
        )
        g = EndpointValue(r, txt)
    end
    if !isnothing(lagrange)
        r = resolve(tab, lagrange)
        _no_endpoint(r, "an integral")
        timed = _is_timed(r)
        f0 = PathValue(r, txt)
    end
    objective!(pre, s.name; mayer=g, lagrange=f0, replace=s.replace)
    return timed
end

# --- constraints -----------------------------------------------------------------------

# the side with the problem, and the constant one
function _sides(a, b, rewritten)
    is_of_problem(a) &&
        is_of_problem(b) &&
        _fail("both sides depend on the problem"; suggestion="write `$rewritten`")
    is_of_problem(a) && return a, b
    is_of_problem(b) && return b, a
    return _fail("no name of the problem in this constraint")
end

function apply_statement!(::Val{:inequality}, pre::PreModel, s::Statement, tab::NameTable)
    rs = map(c -> resolve(tab, c), s.parts)
    if length(rs) == 3
        lower, e, upper = rs
        is_of_problem(e) || _fail("no name of the problem in `$(text(e.captured.expr))`")
        return _constraint!(
            pre,
            s,
            tab,
            e,
            constant(lower, "the lower bound"),
            constant(upper, "the upper bound"),
        )
    end
    a, b = rs
    e, c = _sides(a, b, "$(text(a.captured.expr)) - ($(text(b.captured.expr))) ≤ 0")
    v = constant(c, "the bound")
    return if e === a
        _constraint!(pre, s, tab, e, nothing, v)
    else
        _constraint!(pre, s, tab, e, v, nothing)
    end
end

const BOXES = (:state, :control, :variable)

function _constraint!(pre::PreModel, s::Statement, tab::NameTable, e::Resolved, lb, ub)
    ref = reference(tab, e)
    n = _shown_length(e, tab)
    for b in (lb, ub)
        (isnothing(n) || isnothing(b)) && continue
        length(b) == n || _fail(
            "`$(text(e.captured.expr))` has length $n, and a bound has length $(length(b))";
            suggestion="give one bound per component",
        )
    end
    endpoint = !isdisjoint(e.uses, (:initial, :final))
    path = !isdisjoint(e.uses, (:state, :control))
    kind, kw = if !isnothing(ref) && ref.what in BOXES
        ref.what, (; rg=ref.rg, lb, ub)
    elseif endpoint && (path || _is_timed(e))
        _fail(
            "`$(text(e.captured.expr))` mixes the current time with the initial or final time";
            suggestion="write two constraints",
        )
    elseif path
        :path, (; f=PathFunction(e, statement_text(s.source)), lb, ub)
    elseif _is_timed(e)
        _fail(
            "`$(text(e.captured.expr))` depends on the time only, not on the state nor on the control",
        )
    else
        :boundary, (; f=EndpointFunction(e, statement_text(s.source)), lb, ub)
    end
    _declare!(pre, s, kind, kw)
    return _is_timed(e)
end

# not specialised on `kw`, which holds a function of its own for each statement
function _declare!(pre::PreModel, s::Statement, kind::Symbol, @nospecialize(kw::NamedTuple))
    s.replace && return _redeclare!(pre, s, kind, kw)
    constraint!(pre, kind; label=s.label, kw...)
    return nothing
end

function _redeclare!(
    pre::PreModel, s::Statement, kind::Symbol, @nospecialize(kw::NamedTuple)
)
    l = s.label
    isnothing(l) && _fail(
        "the constraint to replace is given by its label";
        suggestion="write `…, label, replace`",
    )
    old = constraint(pre, l)
    if !isnothing(old) && kind_symbol(declaration_kind(old)) !== kind
        remove_constraint!(pre, l)
        constraint!(pre, kind; label=l, kw...)
    else
        update_constraint!(pre, l; kw...)       # the position is kept
    end
    return nothing
end

# What does not depend on the statements is compiled with the package.
precompile(statement_code, (Expr, Module, LineNumberNode))
precompile(Syntax.bind, (Vector{Statement}, Core.SimpleVector))
precompile(define, (Vector{Statement},))
precompile(apply!, (PreModel, Vector{Statement}))
precompile(NameTable, (PreModel,))
precompile(resolve, (NameTable, Captured))
precompile(reference, (NameTable, Resolved))
for role in (ORDER..., :equation, :inequality, :objective)
    precompile(apply_statement!, (Val{role}, PreModel, Statement, NameTable))
end

end # module
