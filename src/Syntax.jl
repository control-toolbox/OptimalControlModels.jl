"""
Abstract syntax, first half: from a block of Julia code to statements.

Everything here works on expressions, when a macro is expanded, and knows the *shape* of
the statements, not their meaning: which name is the state, the control or a constant of
the user is found later, against a pre-model (`Resolution`). An expression is *captured*
as an ordinary closure in which each place where a name of the problem may stand, a
*site*, is a choice between the value of the problem and the name of the user.
"""
module Syntax

using DocStringExtensions: TYPEDEF, TYPEDFIELDS, TYPEDSIGNATURES
using Unicode: Unicode
using ..Basics: Basics

export Site, Captured, Statement, Derivative
export parse_block, statement_code

# ---------------------------------------------------------------------------------------
# Selectors: what a site reads. Without data, so that the choice is made by the compiler.
# ---------------------------------------------------------------------------------------

"What a site reads: a subtype without data, known to the compiler."
abstract type Selector end

"The name is not one of the problem: it is read in the scope of the user."
struct External <: Selector end
"The time."
struct AtTime <: Selector end
"The state at the current time."
struct StateNow <: Selector end
"The control at the current time."
struct ControlNow <: Selector end
"The state at the initial time."
struct StateInitial <: Selector end
"The state at the final time."
struct StateFinal <: Selector end
"The variable."
struct Variable <: Selector end
"The state at an interior time."
struct StateInterior <: Selector end
"Component `I` of what the selector `S` reads."
struct Component{S<:Selector,I} <: Selector end
"An argument whose value is prepared when the block is run."
struct Prepared{V} <: Selector
    value::V
end
Base.:(==)(a::Prepared, b::Prepared) = isequal(a.value, b.value)
Base.hash(p::Prepared, h::UInt) = hash(p.value, hash(:Prepared, h))
"A group `(e)(t)` whose names are read at the time `t`."
struct Distributed <: Selector end

"Arguments of a function of the path shape."
struct PathPoint{T,X,U,V}
    t::T
    x::X
    u::U
    v::V
end

"Arguments of a function of the endpoint shape."
struct EndPoints{X0,XF,V}
    x0::X0
    xf::XF
    v::V
end

@inline isexternal(::External) = true
@inline isexternal(::Selector) = false

@inline value(p::Prepared, z) = p.value
@inline value(::AtTime, z::PathPoint) = z.t
@inline value(::StateNow, z::PathPoint) = z.x
@inline value(::ControlNow, z::PathPoint) = z.u
@inline value(::Variable, z::Union{PathPoint,EndPoints}) = z.v
@inline value(::StateInitial, z::EndPoints) = z.x0
@inline value(::StateFinal, z::EndPoints) = z.xf
@inline value(::Component{S,I}, z) where {S,I} = value(S(), z)[I]

"""
$(TYPEDEF)

An argument of dimension 1, a number, as a vector of length 1: what `x[1:1](t)` indexes.
"""
struct ScalarVector{T} <: AbstractVector{T}
    "the number"
    x::T
end
Base.size(::ScalarVector) = (1,)
Base.IndexStyle(::Type{<:ScalarVector}) = IndexLinear()
Base.@propagate_inbounds function Base.getindex(v::ScalarVector, i::Int)
    @boundscheck checkbounds(v, i)
    return v.x
end

@inline indexable(x) = x
@inline indexable(x::Number) = ScalarVector(x)

"`x[idx...]`, a view when it is a slice."
Base.@propagate_inbounds slice(x, idx...) = Base.maybeview(x, idx...)

# ---------------------------------------------------------------------------------------
# Data
# ---------------------------------------------------------------------------------------

"""
$(TYPEDEF)

A place of an expression where a name of the problem may stand.

$(TYPEDFIELDS)
"""
struct Site
    "the name"
    name::Symbol
    "`:bare` (`v`), `:call` (`x(a)`, `x[i](a)`), `:group` (`(e)(a)`), `:member` (a name of
    such an `e`), `:other` (`x(a, b)`) or `:prepared` (the `a` of a call that `read_argument`
    knows)"
    kind::Symbol
    "the argument `a`, as written"
    arg::Any
    "position of the function that evaluates `a`, 0 when it uses local names; for `:prepared`, of
    what `read_argument` gives"
    thunk::Int
    "for `v[i]` as argument, position of the function `n -> i`, or 0"
    index::Int
    "for a group, the sites of `e`"
    members::UnitRange{Int}
    "the sites of `a`, used only when the name is not one of the problem"
    inner::UnitRange{Int}
    "for `x[i](a)` and `v[i]`, the index `i` as written, or `nothing`"
    row::Any
    "position of the function `n -> i` when `i` is made of numbers, 0 otherwise; with several
    indices, `i` is their tuple"
    rowthunk::Int
    "number of indices"
    indices::Int
end
function Site(s::Site; arg=s.arg, members=s.members, inner=s.inner, row=s.row)
    return Site(
        s.name, s.kind, arg, s.thunk, s.index, members, inner, row, s.rowthunk, s.indices
    )
end

"""
$(TYPEDEF)

A captured expression.

$(TYPEDFIELDS)
"""
struct Captured
    "the expression, aliases replaced"
    expr::Any
    "its sites"
    sites::Vector{Site}
    "functions without argument, evaluating the arguments of the sites"
    thunks::Vector{Any}
    "`f(S, z)`: the value, for the selectors `S` of the sites and the point `z`"
    f::Any
    "whether the expression is a vector literal, whose value is then a tuple"
    literal::Bool
    "for `x[rg](a)`, `x(a)[rg]` and `v[rg]`, the function `n -> rg`, `n` being the value of
    `end`; with several indices, both are tuples"
    range::Any
    "for a call, what `read_call` gives, or `nothing`"
    call::Any
    "names of the block that are not defined where it is written"
    undefined::Set{Symbol}
end

"""
$(TYPEDEF)

A derivative on the left of an equation: `∂(x)(t)`, `∂(x[rg])(t)`, or a dotted name.

$(TYPEDFIELDS)
"""
struct Derivative
    "what is derived, at its time: `x(t)`, `x[rg](t)`"
    target::Captured
    "whether it is written with a dotted name, which can also be a name of the problem"
    dotted::Bool
end

"""
$(TYPEDEF)

A statement of a block. `role` is one of

  - `:variable`, `:state`, `:control` (`name`, `components`, `parts = (dimension,)`);
  - `:time` (`name`, `parts = (a, b)`);
  - `:equation` (`parts = (left, right)`, and `derivative` when the left may be one; then what
    `read_dynamics` gives);
  - `:inequality` (`parts = (lower, middle, upper)`, with `nothing` for a missing bound;
    for a one-sided form, `parts = (smaller, larger)`);
  - `:objective` (`name` is `:min` or `:max`, `parts = (mayer, lagrange, factors...)`);
  - `:remove` (`name`);
  - `:alias` (`name`), already replaced in the others: only its name matters;
  - `:invalid` (`parts = (reason, suggestion)`).

$(TYPEDFIELDS)
"""
struct Statement
    "role"
    role::Symbol
    "name of what is declared"
    name::Symbol
    "names of the components, empty when not given"
    components::Vector{Symbol}
    "expressions"
    parts::Vector{Any}
    "derivative on the left of an equation"
    derivative::Union{Nothing,Derivative}
    "label of a constraint, or `nothing`"
    label::Union{Nothing,Symbol}
    "whether it replaces a declaration"
    replace::Bool
    "as written"
    source::Any
    "as written, aliases replaced"
    expanded::Any
    "where"
    line::LineNumberNode
end

# ---------------------------------------------------------------------------------------
# Errors of syntax: one per statement, kept as an `:invalid` statement
# ---------------------------------------------------------------------------------------

struct SyntaxFailure <: Exception
    msg::String
    suggestion::Union{String,Nothing}
end
fail_syntax(msg; suggestion=nothing) = throw(SyntaxFailure(msg, suggestion))

"""
$(TYPEDSIGNATURES)

Text of an expression as a user writes it: without line numbers, `x[1](t)` and not
`(x[1])(t)`, and a statement without the parentheses of a tuple.
"""
function text(e)
    inline = String[]
    s = _tidy(string(_inline!(inline, strip_expr(e))))
    for (k, t) in enumerate(inline)
        s = replace(s, _placeholder(k) => t)
    end
    return replace(s, r"\n\s*" => "; ")          # `begin` and `let` blocks on one line
end

# Julia prints `a ? b : c` on several lines: the conditions are printed apart
_placeholder(k) = "__inline_$(k)__"
_inline!(out, e) = e
function _inline!(out, e::Expr)
    if e.head in (:if, :elseif) && length(e.args) == 3
        c, a, b = map(text, e.args)
        push!(out, "($c ? $a : $b)")
        return Symbol(_placeholder(length(out)))
    end
    return Expr(e.head, (_inline!(out, a) for a in e.args)...)
end

function _tidy(s)
    # first, since the next patterns contain indices: `(x[2:var"end"])(0)`
    s = replace(s, "var\"end\"" => "end", "var\"begin\"" => "begin")
    return replace(
        s,
        r"\((\w+(\[(?:[^\[\]]|(?2))*\]))\)(?=\()" => s"\1",      # balanced brackets
        r"\((∂\([^()]*\))\)(?=\()" => s"\1",
        " ^ " => "^",
    )
end

function statement_text(e)
    e isa Expr && e.head === :tuple && return join(map(text, e.args), ", ")
    e isa Expr &&
        e.head === :(=) &&
        return string(text(e.args[1]), " = ", statement_text(e.args[2]))
    return text(e)
end
strip_expr(e) = e
strip_expr(e::QuoteNode) = e
function strip_expr(e::Expr)
    e.head === :macrocall &&
        return Expr(:macrocall, e.args[1], nothing, map(strip_expr, e.args[3:end])...)
    args = Any[strip_expr(a) for a in e.args if !(a isa LineNumberNode)]
    e.head === :block && length(args) == 1 && return args[1]
    return Expr(e.head, args...)
end

# ---------------------------------------------------------------------------------------
# Names
# ---------------------------------------------------------------------------------------

const DOT = '̇'

"The name without its dot (`ẋ₁` → `x₁`), or `nothing` when it has none."
function undotted(s::Symbol)
    t = Unicode.normalize(string(s), :NFD)
    count(==(DOT), t) == 1 || return nothing
    b = Unicode.normalize(replace(t, DOT => ""), :NFC)
    return isempty(b) ? nothing : Symbol(b)
end

"The name derived in `ẋ`, `ẍ` or `∂x`, or `nothing`."
function underived(s::Symbol)
    t = string(s)
    startswith(t, '∂') && length(t) > 1 && return Symbol(chop(t; head=1, tail=0))
    n = Unicode.normalize(t, :NFD)
    b = filter(c -> c != DOT && c != '̈', n)
    return b == n || isempty(b) ? nothing : Symbol(Unicode.normalize(b, :NFC))
end

const SETS = ('R', 'ℝ')
const SUPERSCRIPTS = Dict(c => d for (d, c) in zip(0:9, "⁰¹²³⁴⁵⁶⁷⁸⁹"))

"The dimension written in `R²`, `R¹²` (or `C²`, with other `sets`), or `nothing`."
function superscript_dimension(s::Symbol, sets=SETS)
    t = string(s)
    (first(t) in sets && length(t) > 1) || return nothing
    n = 0
    for c in Iterators.drop(t, 1)
        haskey(SUPERSCRIPTS, c) || return nothing
        n = 10n + SUPERSCRIPTS[c]
    end
    return n
end

"Whether `e` is a broadcast `f.(args...)`."
function _is_broadcast(e)
    return e isa Expr &&
           e.head === :. &&
           length(e.args) == 2 &&
           e.args[2] isa Expr &&
           e.args[2].head === :tuple
end

const ROLES = (:variable, :state, :control, :time)
const DERIVATIVES = (:∂, :derivative)
const INTEGRALS = (:∫, :integral)
const MARKS = (:replace, :remove)
const LESS = (:≤, :<=)
const GREATER = (:≥, :>=)

is_call(e, f::Symbol) = e isa Expr && e.head === :call && e.args[1] === f
is_call(e, fs::Tuple) = e isa Expr && e.head === :call && e.args[1] in fs

# ---------------------------------------------------------------------------------------
# Local names
# ---------------------------------------------------------------------------------------

"Add to `out` the names bound by a pattern: `a`, `(a, b)`, `a::T`, `a=1`, `a...`."
function bound_names!(out, p)
    if p isa Symbol
        push!(out, p)
    elseif p isa Expr && p.head in (:tuple, :parameters)
        foreach(a -> bound_names!(out, a), p.args)
    elseif p isa Expr && p.head in (:(::), :kw, :(=), :...)
        # `::T` binds nothing
        p.head === :(::) && length(p.args) == 1 || bound_names!(out, p.args[1])
    else
        fail_syntax("`$(text(p))` is not understood as a local name")
    end
    return out
end
bound_names(p) = bound_names!(Set{Symbol}(), p)

# ---------------------------------------------------------------------------------------
# A map of an expression that knows the local names
# ---------------------------------------------------------------------------------------

# `visit(e, bound)` is called on each subexpression in a position of value; it returns the
# new expression, calling `descend` for what it does not treat itself.

"""
    descend(visit, e, bound)

`e` with `visit(sub, bound)` applied to its direct subexpressions, `bound` being the
local names where they stand. The forms of Julia that are covered are listed here; any
other one is rejected, rather than read wrongly.
"""
function descend(visit, e::Expr, bound)
    h = e.head
    v(a) = visit(a, bound)
    if h === :call
        f = e.args[1]
        return Expr(:call, f isa Symbol ? f : v(f), map(v, e.args[2:end])...)
    elseif h === :.
        # `a.b`, or a broadcast `f.(a, b)`
        a, b = e.args[1], length(e.args) > 1 ? e.args[2] : nothing
        b isa Expr &&
            b.head === :tuple &&
            return Expr(:., a isa Symbol ? a : v(a), Expr(:tuple, map(v, b.args)...))
        return isnothing(b) ? e : Expr(:., v(a), b)
    elseif h === :kw
        return Expr(:kw, e.args[1], v(e.args[2]))
    elseif h === :parameters
        return Expr(h, (v(explicit_keyword(a)) for a in e.args)...)
    elseif h in (
        :ref,
        :vect,
        :vcat,
        :hcat,
        :row,
        :tuple,
        :&&,
        :||,
        :if,
        :elseif,
        :...,
        :comparison,
        Symbol("'"),
        :string,
        :ncat,
        :nrow,
        :comprehension,
    )
        h === :tuple &&
            any(a -> a isa Expr && a.head === :(=), e.args) &&
            return Expr(
                :tuple, map(a -> if a isa Expr && a.head === :(=)
                    Expr(:(=), a.args[1], v(a.args[2]))
                else
                    v(a)
                end, e.args)...
            )
        h === :comparison &&
            return Expr(h, (isodd(i) ? v(a) : a for (i, a) in enumerate(e.args))...)
        return Expr(h, map(v, e.args)...)
    elseif h in (:typed_comprehension, :typed_vcat, :typed_hcat, :typed_ncat)
        return Expr(h, e.args[1], map(v, e.args[2:end])...)
    elseif h === :(::)
        return Expr(h, v(e.args[1]), e.args[2:end]...)
    elseif h in (:curly, :quote, :inert)
        return e
    elseif h === :generator || h === :flatten
        return first(_generator(visit, e, bound))
    elseif h === :->
        inner = copy(bound)
        args = _lambda_arguments!(visit, _with_keywords(e.args[1]), inner)
        return Expr(:->, args, visit(e.args[2], inner))
    elseif h === :let
        return _let(visit, e, bound)
    elseif h === :block
        return _block(visit, e, bound)
    elseif h === :(=)
        fail_syntax(
            "`$(text(e))`: an assignment is not a value";
            suggestion="define an alias on a line of its own, or use a `let` block",
        )
    end
    return fail_syntax(
        "`$(text(e))`: this form of Julia is not understood in a formula";
        suggestion="move it to a function defined outside the block",
    )
end

# `f(x; a)` and `(; a)` are `a = a`, `(; b.c)` is `c = b.c`
explicit_keyword(a) = a
explicit_keyword(a::Symbol) = Expr(:kw, a, a)
function explicit_keyword(a::Expr)
    is_field = a.head === :. && length(a.args) == 2 && a.args[2] isa QuoteNode
    return is_field ? Expr(:kw, a.args[2].value, a) : a
end

# Julia reads `(y; p=2)`, before `->`, as a block
_with_keywords(p) = p
function _with_keywords(p::Expr)
    p.head === :block || return p
    y, kws... = filter(a -> !(a isa LineNumberNode), p.args)
    kws = (a isa Expr && a.head === :(=) ? Expr(:kw, a.args...) : a for a in kws)
    return Expr(:tuple, Expr(:parameters, kws...), y)
end

# the arguments of an anonymous function, whose default values see the arguments before
# them; their names are added to `inner`
function _lambda_arguments!(visit, p, inner)
    if p isa Expr && p.head in (:tuple, :parameters)
        # the keywords, written first in the expression, come last
        order = sortperm(p.args; by=a -> a isa Expr && a.head === :parameters)
        args = copy(p.args)
        for i in order
            args[i] = _lambda_arguments!(visit, p.args[i], inner)
        end
        return Expr(p.head, args...)
    elseif p isa Expr && p.head in (:kw, :(=))
        default = visit(p.args[2], copy(inner))
        bound_names!(inner, p.args[1])
        return Expr(p.head, p.args[1], default)
    end
    bound_names!(inner, p)
    return p
end

# the iteration of a generator: a later range sees the names of the earlier ones only in
# nested generators (`flatten`)
function _generator(visit, e, bound)
    if e.head === :flatten
        g, inner = _generator(visit, e.args[1], bound)
        return Expr(:flatten, g), inner
    end
    specs = e.args[2:end]
    inner = copy(bound)
    out = Any[]
    for s in specs
        if s isa Expr && s.head === :filter
            names = copy(bound)
            its = Any[]
            for i in s.args[2:end]
                push!(its, Expr(:(=), i.args[1], visit(i.args[2], bound)))
                bound_names!(names, i.args[1])
            end
            push!(out, Expr(:filter, visit(s.args[1], names), its...))
            union!(inner, names)
        else
            push!(out, Expr(:(=), s.args[1], visit(s.args[2], bound)))
            bound_names!(inner, s.args[1])
        end
    end
    return Expr(:generator, visit(e.args[1], inner), out...), inner
end

function _let(visit, e, bound)
    heads = e.args[1]
    heads = heads isa Expr && heads.head === :block ? heads.args : Any[heads]
    inner = copy(bound)
    out = Any[]
    for b in heads
        if b isa Expr && b.head === :(=)
            r = visit(b.args[2], inner)
            bound_names!(inner, b.args[1])
            push!(out, Expr(:(=), b.args[1], r))
        elseif b isa Symbol
            push!(inner, b)
            push!(out, b)
        elseif !(b isa LineNumberNode)
            fail_syntax("`$(text(b))` is not understood in a `let`")
        end
    end
    return Expr(:let, Expr(:block, out...), visit(e.args[2], inner))
end

# a block: its assignments are local to it (a `let` keeps them from the scope of the user)
function _block(visit, e, bound)
    inner = copy(bound)
    locals = Set{Symbol}()
    out = Any[]
    for a in e.args
        if a isa Expr && a.head === :(=)
            a.args[1] isa Expr &&
                a.args[1].head === :call &&
                fail_syntax(
                    "`$(text(a))`: a function cannot be defined in a formula";
                    suggestion="define it outside the block",
                )
            r = visit(a.args[2], inner)
            bound_names!(locals, a.args[1])
            bound_names!(inner, a.args[1])
            push!(out, Expr(:(=), a.args[1], r))
        else
            push!(out, a isa LineNumberNode ? a : visit(a, inner))
        end
    end
    isempty(locals) && return Expr(:block, out...)
    return Expr(:let, Expr(:block, sort!(collect(locals))...), Expr(:block, out...))
end

# ---------------------------------------------------------------------------------------
# Aliases, interpolations
# ---------------------------------------------------------------------------------------

"""
$(TYPEDSIGNATURES)

`e` with the aliases replaced by their expressions, except where a local name hides them.
"""
substitute(e, aliases, bound=Set{Symbol}()) = e
function substitute(e::Symbol, aliases, bound=Set{Symbol}())
    (e in bound || !haskey(aliases, e)) && return e
    a = aliases[e]
    # the names of an alias are those of the block, not local ones
    hidden = intersect(free_names(a), bound)
    isempty(hidden) || fail_syntax(
        "the alias `$e` contains `$(first(hidden))`, which is a local name where `$e` is used";
        suggestion="rename the local name, or write the expression of the alias",
    )
    return a
end
function substitute(e::Expr, aliases, bound=Set{Symbol}())
    isempty(aliases) && return e
    e.head === :$ && return e
    visit(a, b) = substitute(a, aliases, b)
    # the name of a function can be an alias too: `q = x₁`, then `q(0)`
    if e.head === :call && e.args[1] isa Symbol && !Base.isoperator(e.args[1])
        f = substitute(e.args[1], aliases, bound)
        return Expr(:call, f, (visit(a, bound) for a in e.args[2:end])...)
    elseif _is_broadcast(e)
        f = substitute(e.args[1], aliases, bound)
        return Expr(:., f, Expr(:tuple, (visit(a, bound) for a in e.args[2].args)...))
    end
    return descend(visit, e, bound)
end

# ---------------------------------------------------------------------------------------
# Capture
# ---------------------------------------------------------------------------------------

"Place of a function in those that the block makes at run time."
struct Slot
    k::Int
end

"Place of an expression in those that the function `small` of the block evaluates."
struct SmallSlot
    k::Int
end

"One of the expressions of the function `small` of the block."
struct Small
    small::Any
    k::Int
end
(s::Small)(n=0) = s.small(s.k, n)

# The code of the functions of a block: one for each formula, and a single one for all the
# small expressions (arguments of the sites, rows), since the time that Julia takes to
# lower a function grows with the square of the number of its closures.
struct Functions
    formulas::Vector{Any}
    small::Vector{Any}
    n::Symbol               # argument of `small`, the value of `end`
    names::Set{Symbol}      # of the sites: some are names of the user
    known::Dict{Any,Any}    # what the methods of the hooks have already captured
end
Functions() = Functions(Any[], Any[], gensym(:n), Set{Symbol}(), Dict{Any,Any}())

function small!(fs::Functions, e)
    e isa Number && return Constant(e)
    k = findfirst(==(e), fs.small)
    isnothing(k) && (push!(fs.small, e); k=length(fs.small))
    return SmallSlot(k)
end

function _small_code(fs::Functions)
    k = gensym(:k)
    body = foldr(enumerate(fs.small); init=nothing) do (i, e), rest
        return Expr(:if, :($k === $i), e, rest)
    end
    # compiled once, not for each type of `n`: it is called once for each expression
    meta = Expr(:meta, :nospecialize, fs.n)
    return :(($k, $(fs.n)) -> $(Expr(:block, meta, body)))
end

mutable struct Capture
    S::Symbol
    z::Symbol
    sites::Vector{Site}
    thunks::Vector{Any}
    positions::Dict{Any,Int}    # of the arguments already evaluated by a thunk
    interpolated::Set{Symbol}   # names of the interpolated values, seen by the thunks
    functions::Functions
    reader::Any                 # the `Reader` of a formula, or `nothing`: see `read_argument`
end
function Capture(functions, interpolated=Set{Symbol}(), reader=nothing)
    S, z = gensym(:S), gensym(:z)
    return Capture(S, z, Site[], Any[], Dict{Any,Int}(), interpolated, functions, reader)
end

"A function with a constant value: a number in a block is not worth a closure."
struct Constant{T}
    value::T
end
(c::Constant)(args...) = c.value

slot!(fs::Functions, code) = (push!(fs.formulas, code); Slot(length(fs.formulas)))

const RESERVED = (:nothing, :missing, :true, :false, :end, :begin, :(:), :Inf, :NaN)

_ref(s::Symbol) = GlobalRef(Syntax, s)

"The free names of an expression (the names of functions included)."
function free_names(e)
    out = Set{Symbol}()
    visit(a, bound) = a
    visit(a::Symbol, bound) = (a in bound || push!(out, a); a)
    function visit(a::Expr, bound)
        a.head === :$ && return a       # a value of the user, not a name
        (a.head === :call || _is_broadcast(a)) &&
            a.args[1] isa Symbol &&
            visit(a.args[1], bound)
        return descend(visit, a, bound)
    end
    visit(e, Set{Symbol}())
    return out
end

"Whether `e` contains an `end` (or `begin`) of an indexing around it."
open_end(e) = e === :end || e === :begin
open_end(e::Expr) = e.head === :ref ? open_end(e.args[1]) : any(open_end, e.args)

"`e` with the `end` of the indexing around it replaced by `n`, and `begin` by 1."
close_end(e, n) =
    if e === :end
        n
    elseif e === :begin
        1
    else
        e
    end
function close_end(e::Expr, n)
    e.head === :ref && return Expr(:ref, close_end(e.args[1], n), e.args[2:end]...)
    return Expr(e.head, (close_end(a, n) for a in e.args)...)
end

function _thunk!(c::Capture, a, bound)
    open_end(a) && return 0
    names = setdiff(free_names(a), c.interpolated)
    isempty(intersect(names, bound)) || return 0
    return get!(c.positions, a) do
        push!(c.thunks, small!(c.functions, a))
        return length(c.thunks)
    end
end

# `rows` holds the indices of the name itself, in `x[i](a)` or `v[i]`
function _site!(c::Capture, name, kind, arg, bound, rows=())
    thunk = isnothing(arg) ? 0 : _thunk!(c, arg, bound)
    # the argument can be `v[i]`, a free time: its index is evaluated apart
    index = 0
    if base_name(arg) isa Symbol && length(arg.args) == 2
        index = _thunk!(c, close_end(arg.args[2], c.functions.n), bound)
    end
    row, rowthunk = nothing, 0
    if !isempty(rows)
        row = length(rows) == 1 ? only(rows) : Expr(:tuple, rows...)
        if all(_is_numeric, rows) || (length(rows) > 1 && all(_is_numeric_or_all, rows))
            rowthunk = _thunk!(c, _close_rows(rows, c.functions.n), Set{Symbol}())
        end
    end
    push!(
        c.sites, Site(name, kind, arg, thunk, index, 1:0, 1:0, row, rowthunk, length(rows))
    )
    return length(c.sites)
end

# `2`, `end`, `1:end-1`, `[1, 3]`: nothing that can change after the block is run
_is_numeric(e) = e isa Integer || e === :end || e === :begin
function _is_numeric(e::Expr)
    e.head === :vect && return all(_is_numeric, e.args)
    return e.head === :call &&
           e.args[1] in (:(:), :+, :-, :*) &&
           all(_is_numeric, e.args[2:end])
end

_is_numeric_or_all(e) = e === :(:) || _is_numeric(e)

# the indices of an array, `n` being the value of `end`, or the tuple of its values
function _close_rows(rows, n)
    length(rows) == 1 && return close_end(only(rows), n)
    return Expr(:tuple, (close_end(i, :($n[$k])) for (k, i) in enumerate(rows))...)
end

# the argument of the site `k`, walked for the case of a name of the user
function _argument!(visit, c::Capture, k, a, bound)
    from = length(c.sites) + 1
    e = visit(a, bound)
    c.sites[k] = Site(c.sites[k]; inner=from:length(c.sites))
    return e
end

function _choice(c::Capture, k, outside, inside)
    return Expr(:if, :($(_ref(:isexternal))($(c.S)[$k])), outside, inside)
end
_indexable(x) = :($(_ref(:indexable))($x))

# The indexing of `x`, already walked. A slice of a value of the problem is a view; what
# belongs to the user is indexed as in Julia, with a copy.
function _index(c::Capture, x, idx)
    is_choice = x isa Expr && x.head === :if && _is_value(x.args[end])
    is_choice || return _is_value(x) ? _slice(x, idx) : Expr(:ref, x, idx...)
    return Expr(:if, x.args[1], Expr(:ref, x.args[2], idx...), _slice(x.args[3], idx))
end
_is_value(x) = false
function _is_value(x::Expr)
    x.head === :call && return x.args[1] == _ref(:value)
    return x.head === :let && _is_slice(x.args[2])
end
_is_slice(x) = x isa Expr && x.head === :call && x.args[1] == _ref(:slice)
function _slice(x, idx)
    y, n = gensym(:y), gensym(:n)
    if length(idx) > 1
        sized = (
            close_end(i, :($(GlobalRef(Base, :lastindex))($y, $k))) for
            (k, i) in enumerate(idx)
        )
        return Expr(
            :let,
            Expr(:block, :($y = $(_indexable(x)))),
            Expr(:call, _ref(:slice), y, sized...),
        )
    end
    closed = map(i -> close_end(i, n), idx)
    return Expr(
        :let,
        Expr(:block, :($y = $(_indexable(x))), :($n = $(GlobalRef(Base, :lastindex))($y))),
        Expr(:call, _ref(:slice), y, closed...),
    )
end
_value(c::Capture, k) = :($(_ref(:value))($(c.S)[$k], $(c.z)))

# `at` is the argument of the enclosing group `(e)(at)`, or `nothing`
walk(c::Capture, e, bound, at) = e
walk(c::Capture, e::Symbol, bound, at) = _name(c, e, bound, at)
function _name(c::Capture, e::Symbol, bound, at, rows=())
    (e in bound || e in RESERVED) && return e
    k = if isnothing(at)
        _site!(c, e, :bare, nothing, bound, rows)
    else
        _site!(c, e, :member, at, bound, rows)
    end
    return _choice(c, k, e, _value(c, k))
end
function walk(c::Capture, e::Expr, bound, at)
    visit(a, b) = walk(c, a, b, at)
    if is_call(e, INTEGRALS)
        fail_syntax(
            "`$(text(e))`: an integral can only be a term of the cost, possibly with a factor";
            suggestion=_own_function(e),
        )
    elseif is_call(e, DERIVATIVES)
        fail_syntax(
            "`$(text(e))`: a derivative can only be the left-hand side of the dynamics";
            suggestion=_own_function(e),
        )
    elseif e.head === :call || _is_broadcast(e)
        # `x.(t)`, written so by `@.`, is `x(t)`
        dotted = e.head === :.
        call(f, a) = dotted ? Expr(:., f, Expr(:tuple, a)) : Expr(:call, f, a)
        f, args = e.args[1], dotted ? e.args[2].args : e.args[2:end]
        base = f isa Symbol ? f : base_name(f)
        plain = !any(a -> a isa Expr && a.head in (:parameters, :kw, :...), args)
        if plain && !dotted && !isnothing(c.reader)
            x = _read_argument(c, f, args, bound)
            isnothing(x) || return _prepared_call(visit, c, f, args, bound, x)
        end
        if base isa Symbol && !(base in bound) && !Base.isoperator(base)
            if length(args) == 1 && plain
                rows = f isa Symbol ? () : f.args[2:end]
                k = _site!(c, base, :call, args[1], bound, rows)
                inside = _value(c, k)
                a = _argument!(visit, c, k, args[1], bound)
                f isa Symbol && return _choice(c, k, call(f, a), inside)
                idx = map(a -> visit(a, bound), f.args[2:end])
                outside = call(Expr(:ref, base, idx...), a)
                return _choice(c, k, outside, _slice(inside, idx))
            end
            _site!(c, base, :other, nothing, bound)
            f isa Symbol && return descend(visit, e, bound)
        elseif f isa Expr && length(args) == 1 && plain && _distributes(f)
            # the group comes before its members, as a call comes before its argument
            a = args[1]
            k = _site!(c, :_, :group, a, bound)
            inside = walk(c, f, bound, a)
            c.sites[k] = Site(c.sites[k]; members=(k + 1):length(c.sites))
            outside = call(f, _argument!(visit, c, k, a, bound))
            return _choice(c, k, outside, inside)
        end
    elseif e.head === :ref
        # `v[i]`, `x(t)[i]`, or `x[i]` in a group
        a = e.args[1]
        x = a isa Symbol ? _name(c, a, bound, at, e.args[2:end]) : visit(a, bound)
        return _index(c, x, Any[visit(i, bound) for i in e.args[2:end]])
    end
    return descend(visit, e, bound)
end

# what `read_argument` gives for the last argument, or `nothing`; it uses no local name
function _read_argument(c::Capture, f, args, bound)
    n = _function_name(f)
    (n isa Symbol && !(n in bound) && length(args) > 1) || return nothing
    a = args[end]
    isdisjoint(setdiff(free_names(a), c.interpolated), bound) || return nothing
    return read_argument(Val(n), c.reader, f, args, bound)
end
# `x`, then the sites of the argument, for the case where its value is not prepared
function _prepared_call(visit, c::Capture, f, args, bound, x)
    f isa Symbol ? _site!(c, f, :other, nothing, bound) : (f = visit(f, bound))
    others = map(a -> visit(a, bound), args[1:(end - 1)])
    push!(c.thunks, x)
    push!(
        c.sites,
        Site(:_, :prepared, args[end], length(c.thunks), 0, 1:0, 1:0, nothing, 0, 0),
    )
    k = length(c.sites)
    outside = _argument!(visit, c, k, args[end], bound)
    return Expr(:call, f, others..., _choice(c, k, outside, _value(c, k)))
end
# also with a module before the name
function _function_name(f)
    return f isa Expr && f.head === :. && f.args[2] isa QuoteNode ? f.args[2].value : f
end

# `integral(sin, 0, 1)`, a function of the user with a name of the syntax
function _own_function(e)
    f = e.args[1]
    return if f in (:integral, :derivative)
        "write `\$$f(…)` for a function of yours with this name"
    else
        nothing
    end
end

base_name(f) = f isa Expr && f.head === :ref && f.args[1] isa Symbol ? f.args[1] : nothing
# `(u^2)(t)`, `(x₁ + x₂)(t)`: a formula evaluated at a time; not `a.f(t)`, `(s -> s)(t)`
_distributes(f::Expr) = f.head in (:call, :vect, :vcat, :ref, Symbol("'"))

function _is_literal(e)
    return e isa Expr &&
           e.head === :vect &&
           !isempty(e.args) &&
           !any(a -> a isa Expr && a.head in (:..., :parameters, :kw, :(=)), e.args)
end

"""
$(TYPEDSIGNATURES)

The expression `e` captured, its functions being `Slot`s in `functions`, to which their
code is added. With `value=false`, only the sites are kept: the expression is examined,
not evaluated. `interpolated` holds the names of the interpolated values, and `show` gives
an expression as it is displayed. `line` is that of the statement, for the stack traces.
`reader` is given to `read_argument`.
"""
function capture(
    e,
    functions,
    show=identity;
    interpolated=Set{Symbol}(),
    value::Bool=true,
    line::LineNumberNode=LineNumberNode(0),
    reader=nothing,
)
    c = Capture(functions, interpolated, reader)
    literal = _is_literal(e)
    body = walk(c, literal ? Expr(:tuple, e.args...) : e, copy(interpolated), nothing)
    x = e isa Expr && e.head === :call && length(e.args) == 2 ? e.args[1] : e
    range = nothing
    if (base_name(x) isa Symbol || _is_indexed_call(e)) && length(x.args) ≥ 2
        range = small!(functions, _close_rows(x.args[2:end], functions.n))
    end
    f = nothing
    if e isa Number
        f = Constant(e)
    elseif value
        code = Expr(:->, Expr(:tuple, c.S, c.z), Expr(:block, line, body))
        f = slot!(functions, code)
    end
    sites = map(s -> Site(s; arg=show(s.arg), row=show(s.row)), c.sites)
    for s in sites
        s.kind in (:bare, :call, :other, :member) && push!(functions.names, s.name)
    end
    call = _read_call(e, c, functions, show)
    return Captured(show(e), sites, c.thunks, f, literal, range, call, Set{Symbol}())
end

"Whether `e` is `x(a)[i]`."
function _is_indexed_call(e)
    (e isa Expr && e.head === :ref && length(e.args) > 1) || return false
    f = e.args[1]
    return f isa Expr && f.head === :call && length(f.args) == 2 && f.args[1] isa Symbol
end

function _read_call(e, c::Capture, functions, show)
    (e isa Expr && e.head === :call) || return nothing
    n = _function_name(e.args[1])
    return n isa Symbol ? read_call(Val(n), e, c, functions, show) : nothing
end

# The statements with their functions: all that a block does at run time before it is
# resolved, so that the code of a block is short. `missing` holds the undefined names.
bind(x, fs, missing) = x
bind(s::Slot, fs, missing) = fs[s.k]
bind(s::SmallSlot, fs, missing) = Small(fs[end], s.k)
function bind(c::Captured, fs, missing)
    thunks = Any[bind(a, fs, missing) for a in c.thunks]
    f, range = bind(c.f, fs, missing), bind(c.range, fs, missing)
    call = bind(c.call, fs, missing)
    return Captured(c.expr, c.sites, thunks, f, c.literal, range, call, missing)
end
bind(d::Derivative, fs, missing) = Derivative(bind(d.target, fs, missing), d.dotted)
function bind(s::Statement, fs, missing)
    parts = Any[bind(p, fs, missing) for p in s.parts]
    d = bind(s.derivative, fs, missing)
    return Statement(
        s.role,
        s.name,
        s.components,
        parts,
        d,
        s.label,
        s.replace,
        s.source,
        s.expanded,
        s.line,
    )
end
function bind(
    stmts::Vector{Statement},
    fs::Core.SimpleVector,
    names::Vector{Symbol},
    defined::Core.SimpleVector,
)
    missing = Set{Symbol}(n for (n, d) in zip(names, defined) if !d)
    return Statement[bind(s, fs, missing) for s in stmts]
end

# ---------------------------------------------------------------------------------------
# Statements
# ---------------------------------------------------------------------------------------

# What is gathered while the block is read: aliases, and interpolated values, each bound
# once to a new name around the block.
mutable struct Reader
    mod::Module
    aliases::Dict{Symbol,Any}
    interpolated::Vector{Pair{Symbol,Any}}
    functions::Functions
    line::LineNumberNode        # of the statement being read
end

# Hooks for the syntax of other types of problems, internal. The names of the problem are not
# known yet: a method says what can be read in an expression, given by a word that it contains.

"""
    is_role(::Val{word})
    read_role(::Val{word}, r, a, t)

Whether `a = e, word` is a statement, and not an alias; then its `Draft` and the expression with
the aliases replaced, `t` being the tuple on the right.
"""
is_role(@nospecialize(word::Val)) = false
function read_role end

"""
    read_space(::Val{space}, r, name, membership, role, replace; given)

The `Draft` of a declaration whose set contains the space with this name, as `R` in `R²`, or
`nothing`. `given` says whether the components have names.
"""
function read_space(
    @nospecialize(space::Val), r, name, membership, role, replace; given::Bool
)
    return nothing
end

"""
    read_call(::Val{f}, e, c, functions, show)

What can be read in a formula `e` that is a call to the function named `f`, other than its value,
or `nothing`. It is in the field `call` of the `Captured`.
"""
read_call(@nospecialize(f::Val), e, c::Capture, functions, show) = nothing

"""
    read_argument(::Val{f}, r, g, args, bound)

What can be read in the last of the arguments `args` of a call to the function named `f`, written
`g`, in any formula, or `nothing`; `bound` are the local names. `Resolution.prepare` then gives the value of the argument.
"""
read_argument(@nospecialize(f::Val), r, g, args, bound) = nothing

"""
    read_equation(::Val{op}, r, written, x, label, replace)

The `Draft` of an equation whose left-hand side is a call to `op` with a derivative inside, or
`nothing`; `x` is the equation `written` with the aliases replaced.
"""
read_equation(@nospecialize(op::Val), r, written, x, label, replace) = nothing

"""
    read_dynamics(::Val{op}, r, d, right)

Other forms of a dynamics whose right-hand side is a call to `op`, in a vector; they are parts of
the statement, after the two sides.
"""
read_dynamics(@nospecialize(op::Val), r, d::Derivative, right) = Any[]

# the function called, or `nothing`
_operation(e) = e isa Expr && e.head === :call && e.args[1] isa Symbol ? e.args[1] : nothing
strip_block(e) = e isa Expr && e.head === :block ? strip_expr(e) : e

"`e` with the macros expanded and `\$a` replaced by new names bound to the values."
function _prepare(r::Reader, e)
    e isa Expr || return e
    if e.head === :$
        g = gensym(:value)
        push!(r.interpolated, g => e.args[1])
        return g
    elseif e.head === :macrocall
        return _prepare(r, _expand_macro(r, e))
    elseif e.head in (:quote, :inert)
        return e
    end
    return Expr(e.head, (_prepare(r, a) for a in e.args)...)
end

function _expand_macro(r::Reader, e)
    name = e.args[1]
    name isa GlobalRef && (name = name.name)
    shown = name === Symbol("@__dot__") ? "@." : string(name)
    # `@.` would remove the `$` of `$a`, and `a` can be a name of the problem
    shown == "@." && (e = _keep_values(r, e))
    x = try
        macroexpand(r.mod, e)
    catch err
        err isa InterruptException && rethrow()
        err isa LoadError && (err = err.error)
        fail_syntax("the macro `$shown` cannot be expanded: $(Basics.error_text(err))")
    end
    # what a macro can tell the compiler has no place in a formula
    _has_head(x, (:inbounds, :loopinfo, :simdloop, :meta, :gc_preserve, :boundscheck)) &&
        fail_syntax(
            "the macro `$shown` is not understood in a formula"; suggestion="remove it"
        )
    return x
end
_keep_values(r::Reader, e) = e
function _keep_values(r::Reader, e::Expr)
    e.head === :$ && return e.args[1] isa Symbol ? _prepare(r, e) : e
    return Expr(e.head, (_keep_values(r, a) for a in e.args)...)
end
_has_head(e, heads) = false
_has_head(e::Expr, heads) = e.head in heads || any(a -> _has_head(a, heads), e.args)

show_interpolated(r::Reader, e) = e
function show_interpolated(r::Reader, s::String)
    for (g, x) in r.interpolated
        shown = text(Expr(:$, x))
        # not the beginning of a longer generated name
        s = replace(s, "var\"$g\"" => shown, Regex("\\Q$g\\E(?!\\d)") => shown)
    end
    return s
end

# labels, names and criteria are words of the block, not values
function no_interpolation(r::Reader, what, words...)
    for w in words, (g, _) in r.interpolated
        w === g &&
            fail_syntax("$what cannot be the interpolation `$w`"; suggestion="write a name")
    end
    return nothing
end
function show_interpolated(r::Reader, e::Symbol)
    k = findfirst(p -> first(p) === e, r.interpolated)
    return isnothing(k) ? e : Expr(:$, last(r.interpolated[k]))
end
function show_interpolated(r::Reader, e::Expr)
    return Expr(e.head, (show_interpolated(r, a) for a in e.args)...)
end

function capture_expr(r::Reader, e; value=true)
    interpolated = Set{Symbol}(first(p) for p in r.interpolated)
    show(x) = strip_expr(show_interpolated(r, x))
    return capture(e, r.functions, show; interpolated, value, line=r.line, reader=r)
end

struct Draft     # what a statement says, without its source
    role::Symbol
    name::Symbol
    components::Vector{Symbol}
    parts::Vector{Any}
    derivative::Any
    label::Union{Nothing,Symbol}
    replace::Bool
end
function Draft(
    role;
    name=:_,
    components=Symbol[],
    parts=Any[],
    derivative=nothing,
    label=nothing,
    replace=false,
)
    return Draft(role, name, components, parts, derivative, label, replace)
end

"""
$(TYPEDSIGNATURES)

The code that evaluates the block `e` to a vector of `Statement`s, in the scope of the
user. `mod` is the module of the user, where the macros used in the block are expanded.
"""
function statement_code(e, mod::Module, line::LineNumberNode)
    r = Reader(mod, Dict{Symbol,Any}(), Pair{Symbol,Any}[], Functions(), line)
    stmts = Statement[]
    function attempt(f, s, l)
        return try
            f()
        catch err
            err isa SyntaxFailure || rethrow()
            push!(stmts, _invalid(r, s, l, err))
            nothing
        end
    end
    # the aliases first: like the declarations, they can be anywhere in the block
    aliases, others = Any[], Any[]
    for (s, l) in parse_block(e, line)
        attempt(s, l) do
            x = _prepare(r, s)
            if x isa Expr && x.head === :(=) && !_is_declaration(x) && !_has_role(x)
                _alias!(r, x)
                push!(aliases, (x.args[1], s, l))
            else
                push!(others, (x, s, l))
            end
        end
    end
    written = copy(r.aliases)
    for (a, s, l) in aliases
        attempt(s, l) do
            r.aliases[a] = _expand_alias(written, a, Symbol[])
            return push!(stmts, _alias_statement(a, strip_expr(s), l))
        end
    end
    for (x, s, l) in others
        r.line = l
        attempt(() -> push!(stmts, _statement(r, x, s, l)), s, l)
    end
    svec = GlobalRef(Core, :svec)
    names = sort!(collect(setdiff(r.functions.names, (first(p) for p in r.interpolated))))
    code = :($(_ref(:bind))(
        $stmts,
        $svec($(r.functions.formulas...), $(_small_code(r.functions))),
        $names,
        $svec($((Expr(:isdefined, n) for n in names)...)),
    ))
    isempty(r.interpolated) && return code
    return Expr(
        :let, Expr(:block, (Expr(:(=), g, x) for (g, x) in r.interpolated)...), code
    )
end

"""
$(TYPEDSIGNATURES)

The statements of a block, as pairs of an expression and its line; nested blocks are
flattened, and a single statement needs no block.
"""
function parse_block(e, line::LineNumberNode=LineNumberNode(0))
    out = Tuple{Any,LineNumberNode}[]
    _flatten!(out, e, line)
    return out
end
function _flatten!(out, e, line)
    if e isa LineNumberNode
        return e
    elseif e isa Expr && e.head === :block
        for a in e.args
            line = _flatten!(out, a, line)
        end
    else
        push!(out, (e, line))
    end
    return line
end

function _alias_statement(a, e, l)
    return Statement(:alias, a, Symbol[], Any[], nothing, nothing, false, e, e, l)
end

function _invalid(r::Reader, s, l, err)
    e = strip_expr(s)
    parts = Any[show_interpolated(r, m) for m in (err.msg, err.suggestion)]
    return Statement(:invalid, :_, Symbol[], parts, nothing, nothing, false, e, e, l)
end

function _statement(r::Reader, e, s, l)
    d, expanded = _draft(r, e)
    return Statement(
        d.role,
        d.name,
        d.components,
        d.parts,
        d.derivative,
        d.label,
        d.replace,
        strip_expr(s),
        strip_expr(show_interpolated(r, expanded)),
        l,
    )
end

# `x = (q, v) ∈ R², state`
function _is_declaration(e)
    return e.args[2] isa Expr &&
           e.args[2].head === :tuple &&
           !isempty(e.args[2].args) &&
           is_call(e.args[2].args[1], (:∈, :in)) &&
           length(e.args[2].args) > 1
end

# `a = e, role`, which is not an alias; Julia gives the same expression for `a = (e, role)`
is_role_word(w) = w isa Symbol && is_role(Val(w))
_has_role(e) = !isnothing(word_after(is_role_word, e.args[2]))

function _alias!(r::Reader, e)
    a, x = e.args
    if a isa Expr && a.head === :call
        # `f(x) = y` is parsed with a block on the right
        fail_syntax(
            "`=` defines an alias, which is a name without argument; an equation is written with `==`";
            suggestion="write `$(text(a)) == $(text(x))`",
        )
    end
    m = word_after(in(MARKS), x)
    isnothing(m) || fail_syntax(
        "an alias cannot be followed by `$m`: it is local to its block";
        suggestion="remove `$m` (an equation is written with `==`); if it is a value, rename it, or write `\$$m` when it is defined outside the block",
    )
    a isa Symbol || fail_syntax("`$(text(a))` is not the name of an alias")
    no_interpolation(r, "an alias", a)
    haskey(r.aliases, a) && fail_syntax(
        "the alias `$a` is already defined";
        suggestion="rename the second one, or remove the first one",
    )
    is_call(x, (:∈, :in)) && fail_syntax(
        "the role is missing: `$(text(e))` declares nothing";
        suggestion="write `$(text(e)), state` (or `control`, `variable`)",
    )
    r.aliases[a] = x
    return nothing
end

# the first word after the expression of an alias, as in `a = e, replace`, such that
# `is_word(word)`, or `nothing`
function word_after(is_word, x)
    x isa Expr && x.head === :tuple || return nothing
    k = findfirst(is_word, x.args[2:end])
    return isnothing(k) ? nothing : x.args[k + 1]
end

# the expression of the alias `a`, with the aliases it contains replaced; `path` holds
# those being replaced
function _expand_alias(written, a, path)
    a in path && fail_syntax(
        "the alias `$a` is defined from itself";
        suggestion="rename the alias, or write `\$$a` for a value of yours with this name",
    )
    e = written[a]
    inner = Dict{Symbol,Any}(
        b => _expand_alias(written, b, [path; a]) for
        b in free_names(e) if haskey(written, b)
    )
    return substitute(e, inner)
end

function _draft(r::Reader, e)
    # a declaration with the names of its components
    if e isa Expr && e.head === :(=)
        a, t = e.args
        role = word_after(is_role_word, t)
        isnothing(role) || return read_role(Val(role), r, a, t)
        expanded = Expr(:(=), a, _expanded_declaration(r, t))
        return _declaration(r, a, t.args[1], t.args[2:end]; given=true), expanded
    end
    stmt, marks = e isa Expr && e.head === :tuple ? (e.args[1], e.args[2:end]) : (e, Any[])
    no_interpolation(r, "a label or a role", marks...)
    if is_call(stmt, (:∈, :in)) && length(stmt.args) == 3
        _check_membership(stmt, marks)
        d = _declaration(r, stmt.args[2], stmt, marks; given=false)
        return d, _expanded_declaration(r, e)
    end
    if length(marks) == 1 && marks[1] === :remove
        n = _label(stmt)
        no_interpolation(r, "what is removed", n)
        isnothing(n) && fail_syntax(
            "`$(text(stmt))` is not a label nor the name of an argument";
            suggestion="write `label, remove`",
        )
        return Draft(:remove; name=n), e
    end
    label, replace = _marks(marks)
    stmt isa Symbol &&
        haskey(r.aliases, stmt) &&
        fail_syntax(
            "`$stmt` is an alias, not a statement";
            suggestion="write the statement itself: an alias stands for a part of a formula",
        )
    stmt isa Expr && stmt.head === :-> && _check_relations(stmt)
    x = substitute(stmt, r.aliases)
    y = _expanded_derivative(r, stmt, x)
    expanded = isempty(marks) ? y : Expr(:tuple, y, marks...)
    if is_call(stmt, (:→, :(=>))) && length(stmt.args) == 3
        isnothing(label) ||
            fail_syntax("the cost cannot have a label"; suggestion="remove `$label`")
        return _objective(r, x, stmt.args[3], replace), expanded
    end
    return _constraint(r, stmt, x, label, replace), expanded
end

function _check_membership(stmt, marks)
    a, set = stmt.args[2:3]
    interval = set isa Expr && set.head === :vect && length(set.args) == 2
    if !(a isa Symbol) && interval
        l, u = map(text, set.args)
        fail_syntax(
            "`$(text(stmt))` is not a constraint: `∈` declares an argument";
            suggestion="write `$l ≤ $(text(a)) ≤ $u`",
        )
    end
    isempty(marks) && fail_syntax(
        "the role is missing";
        suggestion=if interval
            "write `$(text(stmt)), time`, or `$(text(set.args[1])) ≤ $(text(a)) ≤ $(text(set.args[2]))` for a constraint"
        else
            "write `$(text(stmt)), state` (or `control`, `variable`)"
        end,
    )
    return nothing
end

# `x ∈ R^m, state` or `t ∈ [0, T], time`, with the aliases `m` or `T` replaced
function _expanded_declaration(r::Reader, e)
    m = e.args[1]
    set = substitute(m.args[3], r.aliases)
    return Expr(:tuple, Expr(:call, m.args[1], m.args[2], set), e.args[2:end]...)
end

# `ẇ(t) == …` with an alias `w = x₂` is `∂(x₂)(t) == …`: the dot hides the alias
function _expanded_derivative(r::Reader, written, x)
    (is_call(written, :(==)) && length(written.args) == 3) || return x
    l = written.args[2]
    (l isa Expr && l.head === :call && length(l.args) == 2) || return x
    f, arg = l.args
    b = f isa Symbol ? f : base_name(f)
    (isnothing(b) || haskey(r.aliases, b) || arg isa Number) && return x
    u = undotted(b)
    (isnothing(u) || !haskey(r.aliases, u)) && return x
    target = substitute(f isa Symbol ? u : Expr(:ref, u, f.args[2:end]...), r.aliases)
    left = Expr(:call, Expr(:call, :∂, target), substitute(arg, r.aliases))
    return Expr(:call, :(==), left, x.args[3])
end

_label(l::Symbol) = l
_label(l::Integer) = l < 0 ? nothing : Symbol(:eq, l)
_label(l) = nothing

function _marks(marks)
    replace = !isempty(marks) && marks[end] === :replace
    rest = replace ? marks[1:(end - 1)] : marks
    isempty(rest) && return nothing, replace
    length(rest) == 1 || fail_syntax(
        "too many words after the statement: `$(join(text.(rest), ", "))`";
        suggestion="write one label, then possibly `replace`",
    )
    l = _label(rest[1])
    isnothing(l) && fail_syntax(
        "`$(text(rest[1]))` is not a label";
        suggestion="write a name, or an integer that is not negative",
    )
    l in MARKS && fail_syntax(
        "`$l` cannot be a label, nor stand here";
        suggestion="write `statement, label, replace` or `label, remove`",
    )
    _check_not_reserved(rest[1], "a label")
    return l, replace
end

# `Inf`, `nothing`, … are never read as names of the problem. `true` is an integer for Julia, and
# `:true` in `RESERVED` is equal to the label `1`: only symbols are compared
function _check_not_reserved(n, what)
    (n isa Bool || (n isa Symbol && n in RESERVED)) && fail_syntax(
        "`$n` cannot be $what: it is a value of Julia"; suggestion="choose another name"
    )
    return nothing
end

# --- declarations ----------------------------------------------------------------------

function _declaration(r::Reader, name, membership, marks; given)
    role = marks[1]
    no_interpolation(r, "a role", marks...)
    no_interpolation(r, "the name of an argument", name)
    replace = length(marks) == 2 && marks[2] === :replace
    length(marks) == 1 ||
        replace ||
        fail_syntax(
            "`$(text(marks[2]))` is not understood after the role";
            suggestion="only `replace` can follow",
        )
    role === :parameter && fail_syntax(
        "parameters are not part of the abstract syntax yet";
        suggestion="use a constant, or a variable",
    )
    role in ROLES || fail_syntax(
        "unknown role `$(text(role))`";
        suggestion="the roles are $(join(ROLES, ", ", " and "))",
    )
    _check_not_reserved(name, "the name of an argument")
    name isa Symbol || fail_syntax("`$(text(name))` is not a name")
    set = membership.args[3]
    for space in _spaces(set)
        d = read_space(Val(space), r, name, membership, role, replace; given)
        isnothing(d) || return d
    end
    if role === :time
        given && fail_syntax(
            "the time has no components"; suggestion="write `t ∈ [t0, tf], time`"
        )
        (set isa Expr && set.head === :vect && length(set.args) == 2) || fail_syntax(
            "the time is in an interval"; suggestion="write `$name ∈ [t0, tf], time`"
        )
        bounds = Any[capture_expr(r, substitute(a, r.aliases)) for a in set.args]
        return Draft(:time; name, parts=bounds, replace)
    end
    n = _dimension(set)
    comps = given ? read_components(r, membership) : Symbol[]
    if given
        n == 1 && fail_syntax(
            "a $role of dimension 1 has no other name than its own";
            suggestion="write `$name ∈ R, $role`",
        )
        n isa Integer &&
            n != length(comps) &&
            fail_syntax("$(length(comps)) names for a $role of dimension $n")
    end
    return Draft(
        role;
        name,
        components=comps,
        parts=Any[capture_expr(r, substitute(n, r.aliases))],
        replace,
    )
end

# the names in `(q, v) ∈ R²`
function read_components(r::Reader, membership)
    c = membership.args[2]
    list = c isa Expr && c.head in (:tuple, :vect) ? c.args : Any[c]
    foreach(a -> _check_not_reserved(a, "the name of a component"), list)
    all(a -> a isa Symbol, list) ||
        fail_syntax("the components `$(text(c))` are not a list of names")
    no_interpolation(r, "the name of a component", list...)
    return Symbol[list...]
end

# the names of the spaces in a set, as `C` in `C^n`, `L(C²)` and `C² ⊗ C³`
_spaces(e) = Symbol[]
_spaces(e::Symbol) = [Symbol(rstrip(c -> haskey(SUPERSCRIPTS, c), string(e)))]
function _spaces(e::Expr)
    (e.head === :call && length(e.args) > 1) || return Symbol[]
    return unique!(mapreduce(_spaces, vcat, e.args[1] === :⊗ ? e.args[2:end] : e.args[2:2]))
end

function _dimension(set)
    set in (:R, :ℝ) && return 1
    is_call(set, :^) &&
        length(set.args) == 3 &&
        set.args[2] in (:R, :ℝ) &&
        return set.args[3]
    if set isa Symbol
        n = superscript_dimension(set)
        isnothing(n) || return n
    end
    return fail_syntax(
        "the set `$(text(set))` is not understood"; suggestion="write `R`, `R²` or `R^n`"
    )
end

# --- cost ------------------------------------------------------------------------------

function _objective(r::Reader, x, criterion, replace)
    no_interpolation(r, "the criterion", criterion)
    criterion in (:min, :max) ||
        fail_syntax("the cost goes to `min` or `max`, not `$(text(criterion))`")
    mayer, lagrange, factors = split_cost(x.args[2])
    parts = Any[
        isnothing(mayer) ? nothing : capture_expr(r, mayer),
        isnothing(lagrange) ? nothing : capture_expr(r, lagrange),
        (capture_expr(r, f; value=false) for f in factors)...,
    ]
    return Draft(:objective; name=criterion, parts, replace)
end

_has_integral(e) = false
_has_integral(e::Expr) = is_call(e, INTEGRALS) || any(_has_integral, e.args)

"""
$(TYPEDSIGNATURES)

A cost as `(mayer, lagrange, factors)`: the sum of the terms without integral, the
integrand that gathers the integrals with their factors, and these factors. A missing part
is `nothing`.
"""
function split_cost(e)
    terms = Tuple{Bool,Any}[]          # (positive, term)
    _terms!(terms, e, true)
    factors = Any[]
    mayer = nothing
    lagrange = nothing
    for (positive, x) in terms
        if _has_integral(x)
            y = _integrand!(factors, x)
            lagrange = _add(lagrange, positive, y)
        else
            mayer = _add(mayer, positive, x)
        end
    end
    return mayer, lagrange, factors
end

_add(::Nothing, positive, x) = positive ? x : :(-$x)
_add(s, positive, x) = positive ? :($s + $x) : :($s - $x)

# a sum is opened only when it contains an integral
function _terms!(out, e, positive)
    if _has_integral(e) && is_call(e, :+)
        foreach(a -> _terms!(out, a, positive), e.args[2:end])
    elseif _has_integral(e) && is_call(e, :-)
        length(e.args) == 2 && return _terms!(out, e.args[2], !positive)
        _terms!(out, e.args[2], positive)
        _terms!(out, e.args[3], !positive)
    elseif _has_integral(e) && e.head === :block
        x = strip_expr(e)
        x.head === :block && fail_syntax(
            "the cost is a block of several expressions";
            suggestion="write one sum, in parentheses if it is on several lines",
        )
        _terms!(out, x, positive)
    else
        push!(out, (positive, e))
    end
    return nothing
end

# the integrand of a term `a * ∫(e) * b / c`
function _integrand!(factors, x)
    if is_call(x, INTEGRALS)
        length(x.args) == 2 || fail_syntax(
            "`$(text(x))`: an integral has one argument, the integrand";
            suggestion=_own_function(x),
        )
        _has_integral(x.args[2]) &&
            fail_syntax("`$(text(x))`: an integral inside an integral")
        return x.args[2]
    elseif is_call(x, :*)
        k = findall(_has_integral, x.args)
        length(k) == 1 || fail_syntax("`$(text(x))`: a product of integrals")
        ys = map(enumerate(x.args)) do (i, a)
            i == 1 && return a
            i == only(k) && return _integrand!(factors, a)
            push!(factors, a)
            return a
        end
        return Expr(:call, ys...)
    elseif is_call(x, :/) && length(x.args) == 3 && !_has_integral(x.args[3])
        push!(factors, x.args[3])
        return Expr(:call, :/, _integrand!(factors, x.args[2]), x.args[3])
    end
    below = is_call(x, :/) && length(x.args) == 3 && _has_integral(x.args[3])
    return fail_syntax(
        "`$(text(x))`: an integral can only be a term of the cost, possibly with a factor";
        suggestion=if below
            "`1/2∫(…)` is `1/(2∫(…))` for Julia: write `0.5∫(…)` or `(1/2) * ∫(…)`"
        else
            nothing
        end,
    )
end

# --- constraints and dynamics ------------------------------------------------------------

function _constraint(r::Reader, written, x, label, replace)
    cap(a) = capture_expr(r, a)
    if is_call(x, :(==)) && length(x.args) == 3
        left, right = written.args[2], strip_block(x.args[3])
        q = read_equation(Val(_operation(left)), r, written, x, label, replace)
        isnothing(q) || return q
        d = derivative_of(r, left)
        form = isnothing(d) ? Any[] : read_dynamics(Val(_operation(right)), r, d, right)
        if !isnothing(d) && is_call(left.args[1], DERIVATIVES)
            # `∂(x)(t)`: nothing else than the dynamics
            isnothing(label) || fail_syntax(
                "the dynamics cannot have a label"; suggestion="remove `$label`"
            )
            return Draft(
                :equation;
                parts=Any[nothing, cap(x.args[3]), form...],
                derivative=d,
                replace,
            )
        end
        # the right of a dynamics is a formula, which can be a relation
        isnothing(d) && _check_sides(x)
        return Draft(
            :equation;
            parts=Any[cap(x.args[2]), cap(x.args[3]), form...],
            derivative=d,
            label,
            replace,
        )
    elseif is_call(x, (LESS..., GREATER...)) && length(x.args) == 3
        _check_sides(x)
        a, b = x.args[2:3]
        x.args[1] in GREATER && ((a, b) = (b, a))
        return Draft(
            :inequality;
            name=x.args[1] in LESS ? :≤ : :≥,
            parts=Any[cap(a), cap(b)],
            label,
            replace,
        )
    elseif x isa Expr && x.head === :comparison && length(x.args) == 5
        _check_sides(x)
        a, o1, b, o2, c = x.args
        if o1 in LESS && o2 in LESS
            return Draft(
                :inequality; name=:≤, parts=Any[cap(a), cap(b), cap(c)], label, replace
            )
        elseif o1 in GREATER && o2 in GREATER
            return Draft(
                :inequality; name=:≥, parts=Any[cap(c), cap(b), cap(a)], label, replace
            )
        end
        _check_relations(x)
        fail_syntax(
            "`$(text(x))`: the two relations do not go together";
            suggestion="write `a ≤ e ≤ b` or `b ≥ e ≥ a`",
        )
    end
    _check_relations(x)
    return fail_syntax(
        "`$(text(x))` is not understood";
        suggestion="a statement is a declaration, an equation, an inequality, a cost (`→ min`) or an alias (`=`)",
    )
end

const STRICT = (:<, :>)
const DOTTED = (:.≤, :.<=, :.≥, :.>=, :.==, :.<, :.>)

const RELATIONS = (LESS..., GREATER..., :(==), :!=, :≠, STRICT..., DOTTED...)

is_relation(e) = false
function is_relation(e::Expr)
    return e.head === :comparison || (is_call(e, RELATIONS) && length(e.args) == 3)
end

# `(0 ≤ x₁(t)) ≤ 1` compares a Boolean with 1: it always holds, and is not `0 ≤ x₁(t) ≤ 1`
function _check_sides(x)
    sides = map(strip_block, x.head === :comparison ? x.args[1:2:end] : x.args[2:3])
    k = findfirst(is_relation, sides)
    isnothing(k) && return nothing
    chain = _chain(x, sides)
    return fail_syntax(
        "`$(text(sides[k]))` is a relation, true or false, and not a side of a constraint";
        suggestion=if isnothing(chain)
            "write each relation as a constraint; a Boolean is possible inside a call, as in `ifelse(…)`"
        else
            "write `$(text(chain))` without parentheses"
        end,
    )
end

# `a ≤ e ≤ b` for `(a ≤ e) ≤ b` and `a ≤ (e ≤ b)`, or `nothing`
function _chain(x, sides)
    x.head === :call || return nothing
    (a, b), op = sides, x.args[1]
    same = if op in LESS
        LESS
    elseif op in GREATER
        GREATER
    else
        return nothing
    end
    simple(e) = is_call(e, same) && length(e.args) == 3 && !any(is_relation, e.args[2:3])
    simple(a) &&
        !is_relation(b) &&
        return Expr(:comparison, a.args[2], a.args[1], a.args[3], op, b)
    simple(b) &&
        !is_relation(a) &&
        return Expr(:comparison, a, op, b.args[2], b.args[1], b.args[3])
    return nothing
end

# what looks like a constraint or a cost, and is not
function _check_relations(x)
    x isa Expr || return nothing
    if x.head === :->
        fail_syntax(
            "`$(text(x))`: `->` is a function for Julia";
            suggestion="write `→` or `=>` before `min` or `max`",
        )
    end
    ops = if x.head === :comparison
        x.args[2:2:end]
    elseif x.head === :call
        x.args[1:1]
    else
        ()
    end
    any(in(STRICT), ops) && fail_syntax(
        "`$(text(x))` is not a constraint: an inequality is not strict";
        suggestion="use `≤`, `≥` or `==`",
    )
    any(in(DOTTED), ops) && fail_syntax(
        "`$(text(x))` is not a constraint: a relation has no dot";
        suggestion="use `≤`, `≥` or `==`, which hold for each component",
    )
    x.head === :comparison &&
        length(ops) > 2 &&
        fail_syntax(
            "`$(text(x))` is not a constraint: it has at most two relations, `≤` or `≥`";
            suggestion="write several constraints",
        )
    return nothing
end

# the derivative written on the left of an equation, or `nothing`
function derivative_of(r::Reader, e)
    (e isa Expr && e.head === :call && length(e.args) == 2) || return nothing
    f, arg = e.args
    if is_call(f, DERIVATIVES)
        length(f.args) == 2 || fail_syntax("`$(text(f))`: a derivative has one argument")
        # an alias can stand for a component: `q = x₁`, then `∂(q)(t)`
        x = substitute(f.args[2], r.aliases)
        dotted = false
    else
        b = f isa Symbol ? f : base_name(f)
        (isnothing(b) || haskey(r.aliases, b)) && return nothing
        u = undotted(b)
        isnothing(u) && return nothing
        x = f isa Symbol ? u : Expr(:ref, u, f.args[2:end]...)
        x = substitute(x, r.aliases)
        dotted = true
    end
    if x isa Symbol || base_name(x) isa Symbol
        # the time can be an alias too
        return Derivative(
            capture_expr(r, Expr(:call, x, substitute(arg, r.aliases))), dotted
        )
    end
    return fail_syntax(
        "`$(text(e))`: the derivative is that of the state, or of some of its components";
        suggestion="write `∂(x)(t)`, `∂(x₁)(t)` or `∂(x[1:2])(t)`",
    )
end

end # module
