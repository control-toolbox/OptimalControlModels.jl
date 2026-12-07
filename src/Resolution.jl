"""
Abstract syntax, second half: what the names of a captured expression mean, given the
names of a pre-model, and the functions made from it. Nothing here is specialised on a
statement, except the functions themselves.
"""
module Resolution

using DocStringExtensions
using ..Basics
using ..Arguments
using ..Times
using ..PreModels
using ..Syntax
using ..Syntax:
    Selector, External, AtTime, StateNow, ControlNow, StateInitial, StateFinal, Variable
using ..Syntax: Component, Distributed, PathPoint, EndPoints, free_names, text
import ..Basics: reads_time, obsolete_reason

export NameTable, Resolved, Reference, ResolutionFailure
export resolve, reference, constant, time_bound, is_of_problem, reference_length
export PathFunction, PathValue, EndpointFunction, EndpointValue, StatementFunction

"What is wrong in a statement, found when its names are resolved."
struct ResolutionFailure <: Exception
    reason::String
    suggestion::String
end
_fail(reason; suggestion="") = throw(ResolutionFailure(reason, suggestion))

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
end

function NameTable(pre::PreModel, given::Set{Symbol}=Set{Symbol}())
    names = Dict{Symbol,Tuple{Symbol,Int}}()
    dims = Dict{Symbol,Int}()
    ta = pre.time       # read once: a Union field
    isnothing(ta) || (names[Symbol(name(ta))] = (:time, 0))
    whats = (:state, :control, :variable, keys(pre.extensions)...)
    for what in whats
        a = argument(pre, what)
        isnothing(a) && continue
        n = dims[what] = dimension(a)
        # in dimension 1, the argument is a scalar: its component is itself
        for (i, c) in enumerate(components(a))
            names[Symbol(c)] = (what, n == 1 ? 0 : i)
        end
        names[Symbol(name(a))] = (what, 0)
    end
    # the automatic names `x₁` and `x1` never hide a declared name
    for what in whats
        a = argument(pre, what)
        isnothing(a) && continue
        n = dims[what]
        for i in 1:n, s in (string(i), Arguments._subscript(i))
            get!(names, Symbol(name(a), s), (what, n == 1 ? 0 : i))
        end
    end
    reg = pre.times
    ts = isnothing(reg) ? nothing : (initial_point(reg), final_point(reg))
    ends = isnothing(ts) ? ("", "") : map(p -> _written(p, pre.variable), ts)
    return NameTable(names, dims, ts, ends, given)
end

function _written(p, v)
    is_fixed(p) && return string(time_value(p, nothing))
    i = time_index(p)
    return isnothing(v) || i > dimension(v) ? name(p) : String(components(v)[i])
end

_names_of_problem(tab::NameTable, e) = [s for s in free_names(e) if haskey(tab.names, s)]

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
    "what it reads: `:time`, `:state`, `:control`, `:variable`, `:initial`, `:final`"
    uses::Set{Symbol}
    "dimensions of the state, of the control and of the variable"
    dims::NTuple{3,Int}
    "names of the user that it reads and that are not defined yet"
    undefined::Set{Symbol}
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
    r = Resolved(c, none, Set{Symbol}(), dims, Set{Symbol}())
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
            if any(m -> haskey(tab.names, r.captured.sites[m].name), s.members)
                r.selectors[k] = Distributed()
                _resolve!(r, tab, s.members)
                _check_group(r, tab, s)
            else
                _resolve!(r, tab, s.inner)
            end
        elseif haskey(tab.names, s.name)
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
    return _fail(reason; suggestion="for a product, write `*` before `($a)`")
end

_instant_of(::Selector) = nothing
_instant_of(::Union{StateNow,ControlNow}) = :now
_instant_of(::StateInitial) = :initial
_instant_of(::StateFinal) = :final
_instant_of(::Component{S}) where {S} = _instant_of(S())

function _selector!(r::Resolved, tab, s::Site)
    what, i = tab.names[s.name]
    use, S = if what === :time
        s.kind in (:bare, :member) || _fail(
            "`$(s.name)` is the time, not a function";
            suggestion="write `\$$(s.name)` for a function of yours with this name",
        )
        :time, AtTime
    elseif what === :variable
        s.kind in (:bare, :member) || _fail(
            "`$(s.name)` is in the variable, which does not depend on the time";
            suggestion="write `$(s.name)`, or `\$$(s.name)` for a function of yours with this name",
        )
        :variable, Variable
    elseif what === :state || what === :control
        _at(tab, r.captured, s, what)
    else
        _fail(
            "`$(s.name)` is in the extension argument `$what`, which is not part of the abstract syntax";
            suggestion="use the functional API for this function",
        )
    end
    push!(r.uses, use)
    if !isnothing(s.row) && what !== :time
        e = Expr(:ref, s.name, (s.rowthunk < 0 ? s.row.args : (s.row,))...)
        s.rowthunk < 0 && _fail("`$(text(e))`: the $what has one index")
        if s.rowthunk > 0
            n = i == 0 ? tab.dims[what] : 1
            rg = _call(r.captured.thunks[s.rowthunk], s.row, n)
            _checked_rows(rg, n, e; empty=true)
        end
    end
    return i == 0 ? S() : Component{S,i}()
end

function _at(tab, c::Captured, s::Site, what)
    s.kind === :bare && _fail(
        "the $what `$(s.name)` is used without a time";
        suggestion="write `$(s.name)($(_time_name(tab)))`, or `\$$(s.name)` for a value of yours with this name",
    )
    s.kind === :other && _fail("the $what `$(s.name)` has one argument, a time")
    where = _instant(tab, c, s)
    where === :now && return what === :state ? (:state, StateNow) : (:control, ControlNow)
    if what === :state
        where === :initial && return :initial, StateInitial
        where === :final && return :final, StateFinal
    end
    written = "`$(s.name)($(text(s.arg)))`"
    what === :control && _fail(
        "$written: the control is evaluated at the time `$(_time_name(tab))` only";
        suggestion=if _is_indexed(c.expr, s.name)
            "evaluate it at `$(_time_name(tab))`"
        else
            "write `$(s.name)($(_time_name(tab)))`"
        end,
    )
    where === :outside && _fail(
        "$written: `$(_outside(tab, s.arg))` is a variable outside the block, not in a statement that declares the time `$(_time_name(tab))`";
        suggestion="write `$(s.name)($(_time_name(tab)))` for the current time, or `$(s.name)($(text(Expr(:$, s.arg))))` for the value",
    )
    t0, tf = tab.ends
    return _fail(
        "$written: the state is evaluated at the time `$(_time_name(tab))`, at the initial time or at the final time";
        suggestion="they are `$t0` and `$tf`; interior points are not part of the abstract syntax",
    )
end

_is_indexed(e, name) = false
function _is_indexed(e::Expr, name)
    return (e.head === :ref && e.args[1] === name) || any(a -> _is_indexed(a, name), e.args)
end

function _time_name(tab)
    for (s, (what, _)) in tab.names
        what === :time && return s
    end
    return :t
end

# the instant of a site: `:now`, `:initial`, `:final`, `:other`, or `:outside` for a variable
# that has the value of an end time by chance, as `t = 1.0` when the time is `s ∈ [0, 1]`
function _instant(tab, c::Captured, s::Site)
    isnothing(tab.times) &&
        _fail("the time is not declared"; suggestion="add `t ∈ [t0, tf], time`")
    s.thunk == 0 && return :other        # depends on a local name
    a = s.arg
    a isa Symbol && get(tab.names, a, (:none, 0))[1] === :time && return :now
    p0, pf = tab.times
    i = _variable_index(tab, c, s)
    if !isnothing(i)
        is_free(p0) && time_index(p0) == i && return :initial
        is_free(pf) && time_index(pf) == i && return :final
        return :other
    end
    isempty(_names_of_problem(tab, a)) || return :other
    t = _call(c.thunks[s.thunk], a)
    (t isa Real && !(t isa Bool)) || return :other
    at = if is_fixed(p0) && _same_time(p0, t)
        :initial
    elseif is_fixed(pf) && _same_time(pf, t)
        :final
    else
        return :other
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
function _same_time(p, t)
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
        what, i = get(tab.names, a, (:none, 0))
        what === :variable || return nothing
        return if i > 0
            i
        elseif tab.dims[:variable] == 1
            1
        else
            nothing
        end
    elseif s.index > 0 && get(tab.names, a.args[1], (:none, 0)) == (:variable, 0)
        isempty(_names_of_problem(tab, a.args[2])) || return nothing
        i = _call(c.thunks[s.index], a.args[2], tab.dims[:variable])
        return i isa Integer ? Int(i) : nothing
    end
    return nothing
end

# the value of a thunk; an error of the user's code is reported with the expression
function _call(@nospecialize(f), e, args...)
    return try
        f(args...)
    catch err
        err isa InterruptException && rethrow()
        _fail("`$(text(e))` cannot be evaluated: $(sprint(showerror, err))")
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
    is_of_problem(r) && _fail("$what `$(text(r.captured.expr))` depends on the problem")
    S = Tuple(r.selectors)
    v = _call(r.captured.f, r.captured.expr, S, nothing)
    return r.captured.literal ? [v...] : v
end

"""
$(TYPEDEF)

An expression that is exactly an argument, or some of its components.

$(TYPEDFIELDS)
"""
struct Reference
    "`:state`, `:control`, `:variable`, `:initial` or `:final`"
    what::Symbol
    "components: an integer, a vector of integers, or `nothing` for all"
    rg::Any
    "dimension of the argument"
    n::Int
end

"Number of components of a reference."
reference_length(r::Reference) = isnothing(r.rg) ? r.n : length(r.rg)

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
    s = r.captured.sites[1]
    (base isa Symbol ? base : base.args[1]) === s.name || return nothing
    sel isa Union{External,AtTime,Distributed} && return nothing
    what = only(_use(sel))
    n = tab.dims[what in (:initial, :final) ? :state : what]
    i = tab.names[s.name][2]
    if ranged
        # `q[1](t)` with a component `q`, or rows that depend on the problem: a formula
        (i == 0 && isempty(_names_of_problem(tab, base.args[2]))) || return nothing
        rg = _call(r.captured.range, base.args[2], n)
        rg isa Colon && return Reference(what, nothing, n)
        rg isa Union{Integer,AbstractVector{<:Integer}} ||
            _fail("`$(text(base.args[2]))` is not a set of components")
        return Reference(what, _checked_rows(rg, n, base), n)
    end
    return Reference(what, i == 0 ? nothing : i, n)
end

# in a formula, `x[2:end](t)` can be empty
function _checked_rows(rg, n, e; empty=false)
    if rg isa AbstractVector{Bool}
        length(rg) == n ||
            _fail("`$(text(e))`: a mask of length $(length(rg)) for $n components")
        rg = findall(rg)
    end
    empty || !isempty(rg) || _fail("`$(text(e))` selects no component")
    all(i -> 1 ≤ i ≤ n, rg) || _fail("`$(text(e))` is outside the components 1:$n")
    return rg
end

_use(::StateNow) = (:state,)
_use(::ControlNow) = (:control,)
_use(::Variable) = (:variable,)
_use(::StateInitial) = (:initial,)
_use(::StateFinal) = (:final,)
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
    return _fail(
        "`$(text(r.captured.expr))` is not a bound of the time";
        suggestion="a bound is a number, or one component of the variable",
    )
end

# ---------------------------------------------------------------------------------------
# Functions
# ---------------------------------------------------------------------------------------

# `W` is the statement, as a symbol: it is in the messages and in the display of the
# function, and costs nothing when the function is called.

for (T, doc) in (
    (:PathFunction, "Function of the path shape, in place: `f!(r, t, x, u, v)`."),
    (:PathValue, "Function of the path shape, with a scalar value: `f(t, x, u, v)`."),
    (:EndpointFunction, "Function of the endpoint shape, in place: `f!(r, x0, xf, v)`."),
    (
        :EndpointValue,
        "Function of the endpoint shape, with a scalar value: `g(x0, xf, v)`.",
    ),
)
    @eval begin
        @doc $(
            doc * " Made from a statement; extension arguments are accepted and ignored."
        )
        struct $T{W,F,S<:Tuple}
            "the captured expression"
            f::F
            "selectors of its sites"
            s::S
            "dimensions of the state, of the control and of the variable"
            dims::NTuple{3,Int}
        end
        function $T(r::Resolved, statement::AbstractString)
            f, s = r.captured.f, Tuple(r.selectors)
            return $T{Symbol(statement),typeof(f),typeof(s)}(f, s, r.dims)
        end
        Base.show(io::IO, ::$T{W}) where {W} = print(io, $(string(T)), "(", W, ")")
    end
end

"A function made from a statement."
const StatementFunction = Union{PathFunction,PathValue,EndpointFunction,EndpointValue}

statement_of(::PathFunction{W}) where {W} = W
statement_of(::PathValue{W}) where {W} = W
statement_of(::EndpointFunction{W}) where {W} = W
statement_of(::EndpointValue{W}) where {W} = W

reads_time(@nospecialize(f::StatementFunction)) = any(s -> s isa AtTime, f.s)

# A formula that reads a whole argument was written for its dimension; one that reads a
# component only needs it to exist.
function obsolete_reason(@nospecialize(f::StatementFunction), dims; rows::Bool=false)
    was = NamedTuple{keys(dims)}(f.dims)
    function reason(what)
        now = dims[what] == 0 ? "is removed" : "has dimension $(dims[what])"
        return "`$(statement_of(f))` was written for a $what of dimension $(was[what]), which now $now"
    end
    rows && was.state != dims.state && return reason(:state)
    for s in f.s
        what, i = _read(s)
        isnothing(what) && continue
        (i == 0 ? was[what] == dims[what] : i ≤ dims[what]) || return reason(what)
    end
    return nothing
end

# the argument that a selector reads, and the component (0 for the whole)
_read(::Selector) = nothing, 0
_read(::Union{StateNow,StateInitial,StateFinal}) = :state, 0
_read(::ControlNow) = :control, 0
_read(::Variable) = :variable, 0
_read(::Component{S,I}) where {S,I} = first(_read(S())), I

@inline function (p::PathFunction{W})(r, t, x, u, v, ext...) where {W}
    return _write!(r, p.f(p.s, PathPoint(t, x, u, v)), Val(W))
end
@inline (p::PathValue)(t, x, u, v, ext...) = p.f(p.s, PathPoint(t, x, u, v))
@inline function (p::EndpointFunction{W})(r, x0, xf, v, ext...) where {W}
    return _write!(r, p.f(p.s, EndPoints(x0, xf, v)), Val(W))
end
@inline (p::EndpointValue)(x0, xf, v, ext...) = p.f(p.s, EndPoints(x0, xf, v))

@noinline function _length_error(n, m, ::Val{W}) where {W}
    throw(DimensionMismatch("`$W`: the expression has $m values, $n are expected"))
end

@inline function _write!(r, y::Tuple, w)
    length(r) == length(y) || _length_error(length(r), length(y), w)
    ntuple(i -> (r[firstindex(r) + i - 1]=y[i]; nothing), Val(length(y)))
    return nothing
end
@inline function _write!(r, y::Number, w)
    length(r) == 1 || _length_error(length(r), 1, w)
    r[firstindex(r)] = y
    return nothing
end
@noinline function _matrix_error(y, ::Val{W}) where {W}
    size = join(Base.size(y), "×")
    throw(DimensionMismatch("`$W`: the expression is a $size array, not a vector"))
end
@inline function _write!(r, y, w)
    length(r) == length(y) || _length_error(length(r), length(y), w)
    y isa AbstractArray && size(y, 1) != length(y) && _matrix_error(y, w)
    r .= y
    return nothing
end

end # module
