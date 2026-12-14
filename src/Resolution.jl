"""
Abstract syntax, second half: what the names of a captured expression mean, given the
names of a pre-model, and the functions made from it. Nothing here is specialised on a
statement, except the functions themselves.
"""
module Resolution

using DocStringExtensions: TYPEDEF, TYPEDFIELDS, TYPEDSIGNATURES
using ..Basics
using ..Arguments
using ..Times
using ..PreModels
using ..PreModels: AbstractPart
using ..Syntax
using ..Syntax:
    Selector, External, AtTime, StateNow, ControlNow, StateInitial, StateFinal, Variable
using ..Syntax: StateInterior, Component, Distributed, Prepared
using ..Syntax: PathPoint, EndPoints, free_names, text
using ..Basics: Basics, reads_time, obsolete_reason, unfit_reason

export NameTable, Resolved, Reference, ResolutionFailure
export resolve, reference, constant, time_bound, is_of_problem, reference_length
export lookup, meaning
export PathFunction, PathValue, EndpointFunction, EndpointValue, StatementFunction

"What is wrong in a statement, found when its names are resolved."
struct ResolutionFailure <: Exception
    msg::String
    suggestion::Union{String,Nothing}
end
fail_resolution(msg; suggestion=nothing) = throw(ResolutionFailure(msg, suggestion))

# ---------------------------------------------------------------------------------------
# Names of the problem
# ---------------------------------------------------------------------------------------

"""
$(TYPEDEF)

The names of a pre-model: for each, its argument (`:time`, `:state`, `:control`,
`:variable`, or the key of an extension argument) and its component (0 for the whole).

$(TYPEDFIELDS)
"""
struct NameTable
    "names"
    names::Dict{Symbol,Tuple{Symbol,Int}}
    "dimensions of the arguments"
    dims::Dict{Symbol,Int}
    "initial and final times, or `nothing`"
    times::Union{Nothing,Tuple{AbstractTimePoint,AbstractTimePoint}}
    "the initial and final times as they are written: a value, or a component of the variable"
    ends::Tuple{String,String}
    "names of the user in the declaration of the time, as `T` in `t ∈ [0, T], time`"
    given::Set{Symbol}
    "the state, or `nothing`"
    state::Union{Nothing,AbstractArgument}
    "parts of the problem that can have names too"
    parts::Vector{AbstractPart}
end

# Hooks for the other types of problems, internal. They depend on the type of the state, or on
# that of a part of the pre-model (see `AbstractPart`). `@nospecialize` avoids compiling them
# again for each dimension.

"Add the names that an argument declares to `names`: for each, `(what, component)`."
function declared_meanings!(names, what::Symbol, @nospecialize(a::AbstractArgument))
    n = dimension(a)
    # in dimension 1, the argument is a scalar: its component is itself
    for (i, c) in enumerate(components(a))
        names[Symbol(c)] = (what, n == 1 ? 0 : i)
    end
    names[Symbol(name(a))] = (what, 0)
    return nothing
end

"Add the automatic names `x₁` and `x1` of an argument, which never hide a declared name."
function automatic_meanings!(names, what::Symbol, @nospecialize(a::AbstractArgument))
    n = dimension(a)
    for i in 1:n, s in (string(i), Arguments.subscript(i))
        get!(names, Symbol(name(a), s), (what, n == 1 ? 0 : i))
    end
    return nothing
end

"The component of the state with the name `n` when it is not in the table, or `nothing`."
implicit_component(state, n::Symbol) = nothing

"What the name `n` means in a part, as `(what, index)`, or `nothing`."
part_lookup(::AbstractPart, n::Symbol) = nothing

"What the statements that use the name `n` of a part depend on."
part_meaning(p::AbstractPart, n::Symbol) = part_lookup(p, n)

"""
    misplaced(::Val{what}, tab, s)

Throws for a name that cannot stand in a formula: by default, one of an extension argument.
"""
function misplaced(::Val{what}, tab, s::Site) where {what}
    return fail_resolution(
        "`$(s.name)` is in the extension argument `$what`, which is not part of the abstract syntax";
        suggestion="use the functional API for this function",
    )
end

"""
    prepare(x, tab, c)

The value of an argument of the captured expression `c`, from what `Syntax.read_argument` gives,
or `nothing` when it is an ordinary expression.
"""
prepare(x, tab, c::Captured) = nothing

"Why the prepared value `x` does not fit the state any more, or `nothing`."
prepared_reason(x, state) = nothing

"The size of the state as an array."
array_size(state) = (dimension(state),)

"Whether the formulas can contain the state at an interior time."
has_interior_times(state) = false

"Whether `x(t)[i]` is read as `x[i](t)`, and not as a formula."
has_entries(state) = false

"The captured function `f` of a statement, with what the state requires of its values."
checked_values(state, f, statement::Symbol) = f

function NameTable(pre::PreModel, given::Set{Symbol}=Set{Symbol}())
    names = Dict{Symbol,Tuple{Symbol,Int}}()
    dims = Dict{Symbol,Int}()
    ta = pre.time       # read once: a Union field
    isnothing(ta) || (names[Symbol(name(ta))] = (:time, 0))
    whats = (:state, :control, :variable, keys(pre.extensions)...)
    for what in whats
        a = argument(pre, what)
        isnothing(a) && continue
        dims[what] = dimension(a)
        declared_meanings!(names, what, a)
    end
    for what in whats
        a = argument(pre, what)
        isnothing(a) || automatic_meanings!(names, what, a)
    end
    reg = pre.times
    ts = isnothing(reg) ? nothing : (initial_point(reg), final_point(reg))
    ends = isnothing(ts) ? ("", "") : map(p -> _written(p, pre.variable), ts)
    parts = collect(AbstractPart, values(pre.parts))
    return NameTable(names, dims, ts, ends, given, pre.state, parts)
end

"""
$(TYPEDSIGNATURES)

The argument and the component (0 for the whole) that the name `n` means, or `nothing` when it
is not one of the problem.
"""
function lookup(tab::NameTable, n::Symbol)
    m = get(tab.names, n, nothing)
    isnothing(m) || return m
    for p in tab.parts
        m = part_lookup(p, n)
        isnothing(m) || return m
    end
    i = implicit_component(tab.state, n)
    return isnothing(i) ? nothing : (:state, i)
end
lookup(tab::NameTable, n) = nothing

meaning_of(tab::NameTable, n) = something(lookup(tab, n), (:none, 0))

"""
$(TYPEDSIGNATURES)

What a statement that uses the name `n` depends on: what the name means and, for a name of a part,
what the part says. The statement holds as long as it does not change.
"""
function meaning(tab::NameTable, n::Symbol)
    haskey(tab.names, n) && return tab.names[n]
    k = findfirst(p -> !isnothing(part_lookup(p, n)), tab.parts)
    return isnothing(k) ? lookup(tab, n) : part_meaning(tab.parts[k], n)
end

function _written(p, v)
    is_fixed(p) && return string(time_value(p, nothing))
    i = time_index(p)
    return isnothing(v) || i > dimension(v) ? name(p) : String(components(v)[i])
end

function names_of_problem(tab::NameTable, e)
    return [s for s in free_names(e) if !isnothing(lookup(tab, s))]
end

# ---------------------------------------------------------------------------------------
# Resolution of the sites
# ---------------------------------------------------------------------------------------

"""
$(TYPEDEF)

A captured expression whose names are resolved.

$(TYPEDFIELDS)
"""
struct Resolved
    "the expression"
    captured::Captured
    "one selector per site"
    selectors::Vector{Any}
    "what it reads: `:time`, `:state`, `:control`, `:variable`, `:initial`, `:final`,
    `:interior`"
    uses::Set{Symbol}
    "dimensions of the state, of the control and of the variable"
    dims::NTuple{3,Int}
    "names of the user that it reads and that are not defined yet"
    undefined::Set{Symbol}
    "interior times at which the state is read: `(t, nothing)`, or `(nothing, index)` for a
    component of the variable"
    interior::Vector{Any}
    "the state, on which the checks of the values depend (see `checked_values`)"
    state::Union{Nothing,AbstractArgument}
end

"Whether the expression reads something of the problem."
is_of_problem(r::Resolved) = !isempty(r.uses)

"""
$(TYPEDSIGNATURES)

The expression with the meaning of its names. Throws a `ResolutionFailure` when a name of
the problem is used in a way that has no meaning.
"""
function resolve(tab::NameTable, c::Captured)
    dims = map(a -> get(tab.dims, a, 0), (:state, :control, :variable))
    none = Any[External() for _ in c.sites]
    r = Resolved(c, none, Set{Symbol}(), dims, Set{Symbol}(), Any[], tab.state)
    _resolve!(r, tab, 1:length(c.sites))
    return r
end

# The sites that a site contains follow it: those of its argument are used only when the
# site is a name of the user, those of a group only when it contains a name of the problem.
function _resolve!(r::Resolved, tab, range)
    k = first(range)
    while k ≤ last(range)
        s = r.captured.sites[k]
        next = max(k, last(s.members), last(s.inner)) + 1
        if s.kind === :group
            if any(m -> !isnothing(lookup(tab, r.captured.sites[m].name)), s.members)
                r.selectors[k] = Distributed()
                _resolve!(r, tab, s.members)
                _check_group(r, tab, s)
            else
                _resolve!(r, tab, s.inner)
            end
        elseif s.kind === :prepared
            x = prepare(r.captured.thunks[s.thunk], tab, r.captured)
            isnothing(x) ? _resolve!(r, tab, s.inner) : (r.selectors[k] = Prepared(x))
        elseif !isnothing(lookup(tab, s.name))
            r.selectors[k] = _selector!(r, tab, s)
        else
            s.name in r.captured.undefined && _is_value(s) && push!(r.undefined, s.name)
            _resolve!(r, tab, s.inner)
        end
        k = next
    end
    return nothing
end

# `a`, `x_2(t)` or `x_2(0)`, but not `g(x(t))` nor `g(x(t), u(t))`: a function is often
# defined after the block
_is_value(s::Site) = s.kind in (:bare, :member) || (s.kind === :call && !(s.arg isa Expr))

# `(e)(a)` is the formula `e` at the time `a` only if a state or a control of `e` takes its
# time from `a`, or if they are all at `a` already: otherwise `a` would be ignored, and
# `x(t)(1 - x(t))` is a product for who writes it
function _check_group(r::Resolved, tab, s::Site)
    instants = Set{Symbol}()
    for m in s.members
        i = _instant_of(r.selectors[m])
        isnothing(i) && continue
        site = r.captured.sites[m]
        site.kind === :member && site.arg == s.arg && return nothing
        push!(instants, i)
    end
    at = _instant(tab, r.captured, s)
    length(instants) == 1 && only(instants) === at && return nothing
    a = text(s.arg)
    reason = if at === :other
        "`($a)` after a formula is read as its time, and `$a` is not the time, the initial time nor the final time"
    elseif isempty(instants)
        "`($a)` after a formula is read as its time, and this formula has no state nor control"
    else
        "`($a)` after a formula is read as its time, and this formula is already at another time"
    end
    return fail_resolution(reason; suggestion="for a product, write `*` before `($a)`")
end

_instant_of(::Selector) = nothing
_instant_of(::Union{StateNow,ControlNow}) = :now
_instant_of(::StateInitial) = :initial
_instant_of(::StateFinal) = :final
_instant_of(::StateInterior) = :interior
_instant_of(::Component{S}) where {S} = _instant_of(S())

function _selector!(r::Resolved, tab, s::Site)
    what, i = meaning_of(tab, s.name)
    use, S = if what === :time
        s.kind in (:bare, :member) || fail_resolution(
            "`$(s.name)` is the time, not a function";
            suggestion="write `\$$(s.name)` for a function of yours with this name",
        )
        :time, AtTime
    elseif what === :variable
        s.kind in (:bare, :member) || fail_resolution(
            "`$(s.name)` is in the variable, which does not depend on the time";
            suggestion="write `$(s.name)`, or `\$$(s.name)` for a function of yours with this name",
        )
        :variable, Variable
    elseif what === :state || what === :control
        _at(r, tab, s, what)
    else
        misplaced(Val(what), tab, s)
    end
    push!(r.uses, use)
    if !isnothing(s.row) && what !== :time
        e = Expr(:ref, s.name, (s.indices > 1 ? s.row.args : (s.row,))...)
        if what === :state && i == 0 && _is_matrix(tab)
            _check_entries(r, tab, s, e)
            return S()
        end
        s.indices > 1 && fail_resolution("`$(text(e))`: the $what has one index")
        if s.rowthunk > 0
            n = i == 0 ? tab.dims[what] : 1
            rg = call_reported(r.captured.thunks[s.rowthunk], s.row, n)
            _checked_rows(rg, n, e; empty=true)
        end
    end
    return i == 0 ? S() : Component{S,i}()
end

function _is_matrix(tab)
    state = tab.state       # read once: a Union field
    return !isnothing(state) && length(array_size(state)) == 2
end

function _check_entries(r::Resolved, tab, s::Site, e)
    s.indices == 2 || fail_resolution(
        "`$(text(e))`: the state is a matrix, whose entries have two indices";
        suggestion="write `$(s.name)[i, j]`, or `$(s.name)[:, j]` for a column",
    )
    s.rowthunk > 0 || return nothing
    size = array_size(tab.state::AbstractArgument)
    rgs = call_reported(r.captured.thunks[s.rowthunk], s.row, size)
    for (rg, n) in zip(rgs, size)
        rg isa Colon || _checked_rows(rg, n, e; empty=true)
    end
    return nothing
end

function _at(r::Resolved, tab, s::Site, what)
    c = r.captured
    s.kind === :bare && fail_resolution(
        "the $what `$(s.name)` is used without a time";
        suggestion="write `$(s.name)($(time_variable_name(tab)))`, or `\$$(s.name)` for a value of yours with this name",
    )
    s.kind === :other && fail_resolution("the $what `$(s.name)` has one argument, a time")
    where = _instant(tab, c, s)
    where === :now && return what === :state ? (:state, StateNow) : (:control, ControlNow)
    if what === :state
        where === :initial && return :initial, StateInitial
        where === :final && return :final, StateFinal
        if where === :other && has_interior_times(tab.state)
            p = _interior_time(tab, c, s)
            p in r.interior || push!(r.interior, p)
            return :interior, StateInterior
        end
    end
    written = "`$(s.name)($(text(s.arg)))`"
    what === :control && fail_resolution(
        "$written: the control is evaluated at the time `$(time_variable_name(tab))` only";
        suggestion=if _is_indexed(c.expr, s.name)
            "evaluate it at `$(time_variable_name(tab))`"
        else
            "write `$(s.name)($(time_variable_name(tab)))`"
        end,
    )
    where === :outside && fail_resolution(
        "$written: `$(_outside(tab, s.arg))` is a variable outside the block, not in a statement that declares the time `$(time_variable_name(tab))`";
        suggestion="write `$(s.name)($(time_variable_name(tab)))` for the current time, or `$(s.name)($(text(Expr(:$, s.arg))))` for the value",
    )
    t0, tf = tab.ends
    return fail_resolution(
        "$written: the state is evaluated at the time `$(time_variable_name(tab))`, at the initial time or at the final time";
        suggestion="they are `$t0` and `$tf`; interior points are not part of the abstract syntax",
    )
end

# the interior time of a site whose instant is `:other`: `(t, nothing)` or `(nothing, index)`
function _interior_time(tab, c::Captured, s::Site)
    i = s.thunk == 0 ? nothing : _variable_index(tab, c, s)
    isnothing(i) || return (nothing, i)
    written = "`$(s.name)($(text(s.arg)))`"
    form = "an interior time is a number, or one component of the variable"
    (s.thunk > 0 && isempty(names_of_problem(tab, s.arg))) ||
        fail_resolution("$written: `$(text(s.arg))` is not a time"; suggestion=form)
    t = call_reported(c.thunks[s.thunk], s.arg)
    (t isa Real && !(t isa Bool) && isfinite(t)) ||
        fail_resolution("$written: `$(text(s.arg))` is not a time"; suggestion=form)
    p0, pf = tab.times
    before = is_fixed(p0) && t < time_value(p0, nothing)
    after = is_fixed(pf) && t > time_value(pf, nothing)
    (before || after) && fail_resolution(
        "$written: $t is outside the interval of the time, from `$(tab.ends[1])` to `$(tab.ends[2])`",
    )
    return (t, nothing)
end

_is_indexed(e, name) = false
function _is_indexed(e::Expr, name)
    return (e.head === :ref && e.args[1] === name) || any(a -> _is_indexed(a, name), e.args)
end

function time_variable_name(tab)
    for (s, (what, _)) in tab.names
        what === :time && return s
    end
    return :t
end

# the instant of a site: `:now`, `:initial`, `:final`, `:other`, or `:outside` for a variable
# that has the value of an end time by chance, as `t = 1.0` when the time is `s ∈ [0, 1]`
function _instant(tab, c::Captured, s::Site)
    isnothing(tab.times) &&
        fail_resolution("the time is not declared"; suggestion="add `t ∈ [t0, tf], time`")
    s.thunk == 0 && return :other        # depends on a local name
    a = s.arg
    a isa Symbol && meaning_of(tab, a)[1] === :time && return :now
    p0, pf = tab.times
    i = _variable_index(tab, c, s)
    if !isnothing(i)
        is_free(p0) && time_index(p0) == i && return :initial
        is_free(pf) && time_index(pf) == i && return :final
        return :other
    end
    isempty(names_of_problem(tab, a)) || return :other
    t = call_reported(c.thunks[s.thunk], a)
    (t isa Real && !(t isa Bool)) || return :other
    at = if is_fixed(p0) && same_time(p0, t)
        :initial
    elseif is_fixed(pf) && same_time(pf, t)
        :final
    else
        has_interior_times(tab.state) || return :other
        :other
    end
    return isnothing(_outside(tab, a)) ? at : :outside
end

# the first name of `a` that is a variable of the user and is not in the declaration of the
# time; names of functions, and what Julia exports (`π`, `Float64`), are not variables
function _outside(tab, a)
    a isa Symbol && return a in tab.given || _is_exported(a) ? nothing : a
    (a isa Expr && a.head !== :$) || return nothing
    skip = a.head === :kw || (a.head === :call && a.args[1] isa Symbol)
    for b in a.args[(1 + skip):end]
        n = _outside(tab, b)
        isnothing(n) || return n
    end
    return nothing
end
_is_exported(n::Symbol) = Base.isexported(Base, n) || Base.isexported(Core, n)

# the registry holds the times converted to one float type
function same_time(p, t)
    v = time_value(p, nothing)
    return try
        v == t || v == oftype(v, t)
    catch err
        err isa InterruptException && rethrow()
        false           # a number that cannot be compared with a time
    end
end

# `tf`, `v₂` or `v[2]`: the component of the variable, or `nothing`
function _variable_index(tab, c::Captured, s::Site)
    a = s.arg
    if a isa Symbol
        what, i = meaning_of(tab, a)
        what === :variable || return nothing
        return if i > 0
            i
        elseif tab.dims[:variable] == 1
            1
        else
            nothing
        end
    elseif s.index > 0 && meaning_of(tab, a.args[1]) == (:variable, 0)
        isempty(names_of_problem(tab, a.args[2])) || return nothing
        i = call_reported(c.thunks[s.index], a.args[2], tab.dims[:variable])
        return i isa Integer ? Int(i) : nothing
    end
    return nothing
end

# the value of a thunk; an error of the user's code is reported with the expression
function call_reported(@nospecialize(f), e, args...)
    return try
        f(args...)
    catch err
        err isa InterruptException && rethrow()
        fail_resolution("`$(text(e))` cannot be evaluated: $(Basics.error_text(err))")
    end
end

# ---------------------------------------------------------------------------------------
# Special expressions: constants, references, bounds of the time
# ---------------------------------------------------------------------------------------

"""
$(TYPEDSIGNATURES)

The value of an expression that reads nothing of the problem (`what` says what it is, for
the message otherwise). A vector literal gives a vector.
"""
function constant(r::Resolved, what::String)
    is_of_problem(r) &&
        fail_resolution("$what `$(text(r.captured.expr))` depends on the problem")
    S = Tuple(r.selectors)
    v = call_reported(r.captured.f, r.captured.expr, S, nothing)
    return r.captured.literal ? [v...] : v
end

"""
$(TYPEDEF)

An expression that is exactly an argument, or some of its components.

$(TYPEDFIELDS)
"""
struct Reference
    "`:state`, `:control`, `:variable`, `:initial`, `:final` or `:interior`"
    what::Symbol
    "components: an integer, a vector of integers, or `nothing` for all; `(rows, columns)` for
    the entries of a matrix"
    rg::Any
    "number of components of the argument"
    n::Int
end

"Number of components of a reference."
function reference_length(r::Reference)
    isnothing(r.rg) && return r.n
    return r.rg isa Tuple ? prod(length, r.rg) : length(r.rg)
end

"""
$(TYPEDSIGNATURES)

The `Reference` that the expression is, or `nothing`.
"""
function reference(tab::NameTable, r::Resolved)
    e = r.captured.expr
    isempty(r.selectors) && return nothing
    sel = r.selectors[1]
    ranged = !isnothing(r.captured.range)
    base = e isa Expr && e.head === :call && length(e.args) == 2 ? e.args[1] : e
    (base isa Symbol || ranged) || return nothing
    if Syntax._is_indexed_call(e)
        has_entries(tab.state) || return nothing
        base = Expr(:ref, e.args[1].args[1], e.args[2:end]...)
    end
    s = r.captured.sites[1]
    (base isa Symbol ? base : base.args[1]) === s.name || return nothing
    sel isa Union{External,AtTime,Distributed} && return nothing
    what = only(_use(sel))
    of_state = what in (:state, :initial, :final, :interior)
    n = tab.dims[of_state ? :state : what]
    i = meaning_of(tab, s.name)[2]
    if of_state && i == 0 && _is_matrix(tab)
        size = array_size(tab.state::AbstractArgument)
        ranged || return Reference(what, nothing, prod(size))
        isempty(names_of_problem(tab, Expr(:tuple, base.args[2:end]...))) || return nothing
        return Reference(what, _entries(r, base, size), prod(size))
    end
    if ranged
        # `q[1](t)` with a component `q`, or rows that depend on the problem: a formula
        (i == 0 && isempty(names_of_problem(tab, base.args[2]))) || return nothing
        rg = call_reported(r.captured.range, base.args[2], n)
        rg isa Colon && return Reference(what, nothing, n)
        rg isa Union{Integer,AbstractVector{<:Integer}} ||
            fail_resolution("`$(text(base.args[2]))` is not a set of components")
        return Reference(what, _checked_rows(rg, n, base), n)
    end
    return Reference(what, i == 0 ? nothing : i, n)
end

# the rows and the columns of `U[i, j]`
function _entries(r::Resolved, e, size)
    length(e.args) == 3 || fail_resolution(
        "`$(text(e))`: the state is a matrix, whose entries have two indices"
    )
    rgs = call_reported(r.captured.range, e, size)
    return map(rgs, size) do rg, n
        rg isa Colon && return 1:n
        rg isa Union{Integer,AbstractVector{<:Integer}} ||
            fail_resolution("`$(text(e))` is not a set of entries")
        return _checked_rows(rg, n, e)
    end
end

# in a formula, `x[2:end](t)` can be empty
function _checked_rows(rg, n, e; empty=false)
    if rg isa AbstractVector{Bool}
        length(rg) == n || fail_resolution(
            "`$(text(e))`: a mask of length $(length(rg)) for $n components"
        )
        rg = findall(rg)
    end
    empty || !isempty(rg) || fail_resolution("`$(text(e))` selects no component")
    all(i -> 1 ≤ i ≤ n, rg) ||
        fail_resolution("`$(text(e))` is outside the components 1:$n")
    return rg
end

_use(::StateNow) = (:state,)
_use(::ControlNow) = (:control,)
_use(::Variable) = (:variable,)
_use(::StateInitial) = (:initial,)
_use(::StateFinal) = (:final,)
_use(::StateInterior) = (:interior,)
_use(::Component{S}) where {S} = _use(S())

"""
$(TYPEDSIGNATURES)

A bound of the time: `(value, nothing)` when it is fixed, `(nothing, index)` when it is a
component of the variable.
"""
function time_bound(tab::NameTable, r::Resolved)
    is_of_problem(r) || return constant(r, "the time"), nothing
    ref = reference(tab, r)
    if !isnothing(ref) && ref.what === :variable
        isnothing(ref.rg) && ref.n == 1 && return nothing, 1
        ref.rg isa Integer && return nothing, Int(ref.rg)
    end
    return fail_resolution(
        "`$(text(r.captured.expr))` is not a bound of the time";
        suggestion="a bound is a number, or one component of the variable",
    )
end

# ---------------------------------------------------------------------------------------
# Functions
# ---------------------------------------------------------------------------------------

# `W` is the statement, as a symbol: it is in the messages and in the display of the
# function, and costs nothing when the function is called.

"A function made from a statement."
abstract type StatementFunction{W} end

statement_of(::StatementFunction{W}) where {W} = W

# the same function, with equal prepared values
function Base.:(==)(a::F, b::F) where {F<:StatementFunction}
    return a === b || (a.f === b.f && a.dims == b.dims && a.s == b.s)
end
Base.:(==)(a::StatementFunction, b::StatementFunction) = false
Base.hash(a::StatementFunction, h::UInt) = hash(a.s, hash(a.dims, hash(a.f, h)))

# defines the type `T` of the functions of one shape
macro statement_function(T, doc)
    doc *= " Made from a statement; extension arguments are accepted and ignored."
    return esc(
        quote
            @doc $doc struct $T{W,F,S<:Tuple} <: $StatementFunction{W}
                "the captured expression"
                f::F
                "selectors of its sites"
                s::S
                "dimensions of the state, of the control and of the variable"
                dims::NTuple{3,Int}
            end
            function $T(r::$Resolved, statement::AbstractString)
                f = $checked_values(r.state, r.captured.f, Symbol(statement))
                s = Tuple(r.selectors)
                return $T{Symbol(statement),typeof(f),typeof(s)}(f, s, r.dims)
            end
            Base.show(io::IO, ::$T{W}) where {W} = print(io, $(string(T)), "(", W, ")")
        end
    )
end

@statement_function PathFunction "Function of the path shape, in place: `f!(r, t, x, u, v)`."
@statement_function PathValue "Function of the path shape, with a scalar value: `f(t, x, u, v)`."
@statement_function EndpointFunction "Function of the endpoint shape, in place: `f!(r, x0, xf, v)`."
@statement_function EndpointValue "Function of the endpoint shape, with a scalar value: `g(x0, xf, v)`."

Basics.reads_time(@nospecialize(f::StatementFunction)) = any(s -> s isa AtTime, f.s)

# A formula that reads a whole argument was written for its dimension; one that reads a
# component only needs it to exist.
function Basics.obsolete_reason(@nospecialize(f::StatementFunction), dims; rows::Bool=false)
    was = NamedTuple{keys(dims)}(f.dims)
    rows &&
        was.state != dims.state &&
        return _obsolete_text(statement_of(f), :state, was, dims)
    for s in f.s
        what = _obsolete_argument(s, was, dims)
        isnothing(what) || return _obsolete_text(statement_of(f), what, was, dims)
    end
    return nothing
end

# the argument whose dimension no longer fits what the selector reads, or `nothing`
function _obsolete_argument(s, was, dims)
    what, i = _read(s)
    isnothing(what) && return nothing
    return (i == 0 ? was[what] == dims[what] : i ≤ dims[what]) ? nothing : what
end
function _obsolete_text(statement, what, was, dims)
    now = dims[what] == 0 ? "is removed" : "has dimension $(dims[what])"
    return "`$statement` was written for a $what of dimension $(was[what]), which now $now"
end

function Basics.unfit_reason(@nospecialize(f::StatementFunction), @nospecialize(state))
    for s in f.s
        reason = s isa Prepared ? prepared_reason(s.value, state) : nothing
        isnothing(reason) || return "`$(statement_of(f))`: $reason"
    end
    return nothing
end

# the same, for a function whose type is known to the compiler: one selector after the other
Basics.typed_reads_time(f::StatementFunction) = _any_time(f.s...)
_any_time() = false
_any_time(s, rest...) = s isa AtTime || _any_time(rest...)
function Basics.typed_misfit(f::F, dims, state, rows::Bool) where {F<:StatementFunction}
    was = NamedTuple{keys(dims)}(f.dims)
    what = rows && was.state != dims.state ? :state : _first_obsolete(was, dims, f.s...)
    what === nothing || return _obsolete_text(statement_of(f), what, was, dims)
    reason = _first_unfit(state, f.s...)
    return reason === nothing ? nothing : "`$(statement_of(f))`: $reason"
end
_first_obsolete(was, dims) = nothing
function _first_obsolete(was, dims, s, rest...)
    what = _obsolete_argument(s, was, dims)
    return what === nothing ? _first_obsolete(was, dims, rest...) : what
end
_first_unfit(state) = nothing
function _first_unfit(state, s, rest...)
    reason = s isa Prepared ? prepared_reason(s.value, state) : nothing
    return reason === nothing ? _first_unfit(state, rest...) : reason
end

# the argument that a selector reads, and the component (0 for the whole)
_read(::Selector) = nothing, 0
_read(::Union{StateNow,StateInitial,StateFinal,StateInterior}) = :state, 0
_read(::ControlNow) = :control, 0
_read(::Variable) = :variable, 0
_read(::Component{S,I}) where {S,I} = first(_read(S())), I

@inline function (p::PathFunction{W})(r, t, x, u, v, ext...) where {W}
    return write_values!(r, p.f(p.s, PathPoint(t, x, u, v)), Val(W))
end
@inline function (p::PathValue{W})(t, x, u, v, ext...) where {W}
    return scalar_value(p.f(p.s, PathPoint(t, x, u, v)), Val(W))
end
@inline function (p::EndpointFunction{W})(r, x0, xf, v, ext...) where {W}
    return write_values!(r, p.f(p.s, EndPoints(x0, xf, v)), Val(W))
end
@inline function (p::EndpointValue{W})(x0, xf, v, ext...) where {W}
    return scalar_value(p.f(p.s, EndPoints(x0, xf, v)), Val(W))
end

"""
    scalar_value(y, ::Val{W})

The value `y` of a cost, the statement `W`: an array throws a `DimensionMismatch`. This is known
from the type of `y`, so that nothing of the check is left in the function of a scalar cost.
"""
@inline scalar_value(y, w) = y
@noinline function scalar_value(y::AbstractArray, ::Val{W}) where {W}
    size = if ndims(y) == 1
        "a vector of length $(length(y))"
    else
        "a $(join(Base.size(y), "×")) array"
    end
    throw(DimensionMismatch("`$W`: the cost is $size, not a number"))
end

# The messages of `length_error` and `_matrix_error` are lazy: building a string in a function
# called at run time would keep it from being compiled for a GPU.
@noinline function length_error(n, m, ::Val{W}) where {W}
    throw(
        DimensionMismatch(
            LazyString("`", W, "`: the expression has ", m, " values, ", n, " are expected")
        ),
    )
end

@inline function write_values!(r, y::Tuple, w)
    length(r) == length(y) || length_error(length(r), length(y), w)
    ntuple(i -> (r[firstindex(r) + i - 1]=y[i]; nothing), Val(length(y)))
    return nothing
end
@inline function write_values!(r, y::Number, w)
    length(r) == 1 || length_error(length(r), 1, w)
    r[firstindex(r)] = y
    return nothing
end
# a size, written `2×3` in a lazy message
struct ArraySize{N}
    size::NTuple{N,Int}
end
Base.show(io::IO, s::ArraySize) = join(io, s.size, "×")
@noinline function _matrix_error(y, ::Val{W}) where {W}
    size = ArraySize(Base.size(y))
    throw(
        DimensionMismatch(
            LazyString("`", W, "`: the expression is a ", size, " array, not a vector")
        ),
    )
end
@inline function write_values!(r, y::AbstractArray, w)
    length(r) == length(y) || length_error(length(r), length(y), w)
    size(y, 1) != length(y) && _matrix_error(y, w)
    r .= y
    return nothing
end
# Any other value: a scalar if it has no length (a type of number that is not a `Number`),
# otherwise a collection, such as a generator.
@inline function write_values!(r, y::Y, w) where {Y}
    if hasmethod(length, Tuple{Y})
        length(r) == length(y) || length_error(length(r), length(y), w)
        r .= y
    else
        length(r) == 1 || length_error(length(r), 1, w)
        r[firstindex(r)] = y
    end
    return nothing
end

end # module
