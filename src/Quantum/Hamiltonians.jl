"""
Abstract syntax of the Hamiltonians: the tree of a captured Hamiltonian, read with the names
of a pre-model, as a list of terms. The algebra is done here on numbers, operators and functions
of the statement, so that nothing is compiled for an operator.
"""
module Hamiltonians

using DocStringExtensions: TYPEDEF, TYPEDFIELDS, TYPEDSIGNATURES
using LinearAlgebra: UniformScaling, norm
using ..Basics
using ..Basics: name
using ..Arguments: subscript
using ..Operators
using ..PreModels
using ..QuantumSetters: OperatorTable, merged_parts, operator_sources
using ..Functionals: Expectation, expectation, operator_reason
using ..Schrodinger: QuantumState, _sites_text, hermitian
using ..Schrodinger: Schrodinger, CoefficientText, WrittenCoefficient
using ..Syntax: Captured
using ..Syntax: free_names, substitute, text
using ..QuantumSyntax
using ..Resolution:
    Resolution, NameTable, Resolved, constant, is_of_problem, lookup, resolve
using ..Resolution:
    call_reported, fail_resolution, meaning_of, names_of_problem, time_variable_name
using ..Resolution: Resolution, prepare, prepared_reason
using ..QuantumResolution
using ..QuantumResolution: _numbered
using ..Basics: Basics, reads_time, obsolete_reason

export ParsedTerm, hamiltonian_terms_of, factor_value

# ---------------------------------------------------------------------------------------
# Coefficients
# ---------------------------------------------------------------------------------------

"""
$(TYPEDEF)

The coefficient of a term, `a(t, u, v)`: a number times the factors of the summand that read
something of the problem. The terms of a sum over the sites have coefficients of one type, and
so have those that are one component of the control.

It is plain data when what the factors capture is, so that it can be called on a GPU: what is
written in the statement is in the term (`CoefficientText`).

$(TYPEDFIELDS)
"""
struct Coefficient{T<:Real,F<:Tuple}
    "product of the constants"
    scale::T
    "factors, as functions `l(t, u, v)`"
    factors::F
end

# One component of the control or of the variable, or the time: a factor without a function of its own. The
# index is 0 for an argument of dimension 1, a number.
struct Entry{W,Scalar}
    index::Int
    dimension::Int
end
Entry(what::Symbol, i::Int, n::Int) = Entry{what,n == 1}(n == 1 ? 0 : i, n)
@inline (e::Entry{:time,true})(t, u, v) = t
@inline (e::Entry{:control,true})(t, u, v) = u
@inline (e::Entry{:control,false})(t, u, v) = u[e.index]
@inline (e::Entry{:variable,true})(t, u, v) = v
@inline (e::Entry{:variable,false})(t, u, v) = v[e.index]

Basics.reads_time(::Entry{W}) where {W} = W === :time
# why a factor, called `name` in the message, no longer fits arguments of these dimensions, or `nothing`
_obsolete_factor(@nospecialize(f), name, dims) = obsolete_reason(f, dims)
_obsolete_factor(::Entry{:time}, name, dims) = nothing
function _obsolete_factor(e::Entry{W}, name, dims) where {W}
    now = dims[W]
    (e.dimension == 1 ? now == 1 : now > 1 && e.index ≤ now) && return nothing
    is = now == 0 ? "is removed" : "has dimension $now"
    return "$name was written for a $W of dimension $(e.dimension), which now $is"
end

# a factor of the denominator
struct Inverse{F}
    f::F
end
@inline (g::Inverse)(t, u, v) = inv(g.f(t, u, v))
_inverted(g) = Inverse(g)
_inverted(g::Inverse) = g.f

@inline (a::Coefficient)(t, u, v, ext...) = _times(a.scale, nothing, a.factors, t, u, v)
# The product of the numbers, `c`, and that of the arrays, `y`, are separate, since a number times
# an array makes a new one: `2 * u(t)' * u(t)` is `2 * (u(t)' * u(t))`, without allocation.
@inline _times(c, ::Nothing, ::Tuple{}, t, u, v) = c
@inline _times(c, y, ::Tuple{}, t, u, v) = c * y
@inline function _times(c, y, fs::Tuple, t, u, v)
    d, z = _product(c, y, first(fs)(t, u, v))
    return _times(d, z, Base.tail(fs), t, u, v)
end
@inline _product(c, y, x::Number) = (c * x, y)
@inline _product(c, ::Nothing, x::Number) = (c * x, nothing)
@inline _product(c, ::Nothing, x) = (c, x)
@inline _product(c, y, x) = _product(c, nothing, y * x)

_function(@nospecialize(f)) = f
_function(@nospecialize(g::Inverse)) = g.f
# in a vector, so that nothing is compiled for each tuple
_factors(@nospecialize(a::Coefficient)) = _list(a.factors)
_list(@nospecialize(fs::Tuple)) = Any[_function(getfield(fs, k)) for k in 1:nfields(fs)]
_formula(::FactorValue{W}) where {W} = W
# for the message of a value that is not real: the factors that are formulas have their text in
# their type, and the others are components, which are real
function Schrodinger.coefficient_text(@nospecialize(a::Coefficient))
    fs = [_formula(f) for f in _factors(a) if f isa FactorValue]
    return isempty(fs) ? "" : ", with `$(join(fs, "` and `"))`,"
end
Basics.reads_time(@nospecialize(a::Coefficient)) = any(reads_time, _factors(a))
Basics.reads_time(@nospecialize(a::WrittenCoefficient)) = reads_time(a.coefficient)
function Basics.obsolete_reason(
    @nospecialize(a::WrittenCoefficient), dims; rows::Bool=false
)
    return _obsolete(a.coefficient, [string("`", x, "`") for x in a.text.factors], dims)
end
# without its text, when the coefficient of a term is given to a setter
function Basics.obsolete_reason(@nospecialize(a::Coefficient), dims; rows::Bool=false)
    return _obsolete(a, fill("a coefficient of the Hamiltonian", length(a.factors)), dims)
end
function _obsolete(@nospecialize(a::Coefficient), names, dims)
    for (f, name) in zip(_factors(a), names)
        reason = _obsolete_factor(f, name, dims)
        isnothing(reason) || return reason
    end
    return nothing
end

# ---------------------------------------------------------------------------------------
# Monomials
# ---------------------------------------------------------------------------------------

# A summand being read: scale * unit * factors * operator, where the scale is real and the unit
# holds the complex constants. The operator is `nothing` as long as there is none. A factor is a
# function and its expression, for the display.
struct Monomial
    scale::Real
    unit::Number
    factors::Vector{Pair{Any,Any}}
    uses::Set{Symbol}
    operator::Union{Nothing,LocalOperator}
end
Monomial(c::Real) = Monomial(c, true, Pair{Any,Any}[], Set{Symbol}(), nothing)
function Monomial(c::Complex)
    return if isreal(c)
        Monomial(real(c))
    else
        Monomial(true, c, Pair{Any,Any}[], Set{Symbol}(), nothing)
    end
end
Monomial(P::LocalOperator) = Monomial(true, true, Pair{Any,Any}[], Set{Symbol}(), P)

function Monomial(@nospecialize(f), e, uses::Set{Symbol})
    return Monomial(true, true, Pair{Any,Any}[f => e], copy(uses), nothing)
end

_is_constant(m::Monomial) = isempty(m.factors)
_negative(m::Monomial) = Monomial(-m.scale, m.unit, m.factors, m.uses, m.operator)

_product(::Nothing, ::Nothing) = nothing
_product(P, ::Nothing) = P
_product(::Nothing, P) = P
_product(P, Q) = P * Q
function Base.:*(a::Monomial, b::Monomial)
    return Monomial(
        a.scale * b.scale,
        a.unit * b.unit,
        Pair{Any,Any}[a.factors; b.factors],
        union(a.uses, b.uses),
        _product(a.operator, b.operator),
    )
end

# ---------------------------------------------------------------------------------------
# Reading a tree
# ---------------------------------------------------------------------------------------

struct Context
    tab::NameTable
    dims::Vector{Int}
    sources::AbstractDict{Symbol,Any}
    placed::Dict{Any,LocalOperator}         # operators already placed on their sites
    resolved::IdDict{Any,Resolved}
    undefined::Set{Symbol}
    what::String                            # what is read, for the messages
end

# whether the node contains an operator that the algebra can reach
_has_operator(c::Context, n::Factor) = false
_has_operator(c::Context, n::Placed) = meaning_of(c.tab, n.name)[1] === :operator
_has_operator(c::Context, n::Sum) = any(t -> _has_operator(c, t[2]), n.terms)
_has_operator(c::Context, n::Product) = any(t -> _has_operator(c, t[2]), n.factors)
_has_operator(c::Context, n::Power) = _has_operator(c, n.base)
_has_operator(c::Context, n::Adjoint) = _has_operator(c, n.of)
_has_operator(c::Context, n::Each) = _has_operator(c, n.body)

_values(f::Factor, locals) = isempty(f.locals) ? () : locals

# the expression of a factor, where the indices of the sums have their values
function _with_values(f::Factor, locals)
    e = QuantumSyntax.expression(f)
    isempty(f.locals) && return e
    values = Dict{Symbol,Any}(n => x for (n, x) in zip(f.locals, locals) if x isa Number)
    return substitute(e, values)
end

# names of operators where they have no meaning
function _check_names(c::Context, n::Factor)
    for s in n.captured.sites
        s.kind === :group && continue
        pieces = joined_operators(c.tab, s.name)
        if !isnothing(pieces) && isnothing(lookup(c.tab, s.name))
            fail_resolution(
                "`$(s.name)`: the product of operators is written with `*`";
                suggestion="write `$(join(pieces, "*"))`",
            )
        end
        what, i = meaning_of(c.tab, s.name)
        what === :operator || continue
        i == 0 &&
            s.indices == 0 &&
            s.kind === :bare &&
            fail_resolution(
                "the operator `$(s.name)` has no site";
                suggestion="write `$(s.name)₁`, or `$(s.name)[a]` for the site `a`",
            )
        e = QuantumSyntax.expression(n)
        # `H(t)`, the alias being replaced by its expression
        f = e isa Expr && e.head === :call ? e.args[1] : nothing
        called = f === s.name || (f isa Expr && f.head in (:call, :ref))
        fail_resolution(
            "`$(text(e))` is not a sum of products of a real coefficient and operators";
            suggestion=if called
                "an alias and an operator are written without argument: `H`, and not `H(t)`"
            else
                "write the $(c.what) with `+`, `-`, `*`, `/`, `^`, `'` and `∑`"
            end,
        )
    end
    return nothing
end

function _resolve(c::Context, n::Factor)
    return get!(c.resolved, n) do
        _check_names(c, n)
        r = resolve(c.tab, n.captured)
        isdisjoint(r.uses, (:state, :initial, :final, :interior)) || fail_resolution(
            "the Hamiltonian contains the state, in `$(text(QuantumSyntax.expression(n)))`";
            suggestion="its coefficients depend on the time, the control and the variable only",
        )
        union!(c.undefined, r.undefined)
        return r
    end
end

# A factor without operator. Without names of the problem, its value is read now.
function _factor(c::Context, n::Factor, locals)
    r = _resolve(c, n)
    e = QuantumSyntax.expression(n)
    if !is_of_problem(r)
        v = _constant(n, e, _values(n, locals))
        v isa UniformScaling && (v = v.λ)
        v isa Union{Number,LocalOperator} && return Monomial(v)
        fail_resolution(
            "`$(text(e))` is a `$(typeof(v))`, not a number";
            suggestion=if v isa AbstractMatrix
                p = size(v, 1) == prod(c.dims) ? length(c.dims) : 1
                "declare the matrix, as in `W = $(text(e)), operator`, and write its sites, as in `W[$(join(1:min(p, 3), ", "))$(p > 3 ? ", …" : "")]`"
            else
                nothing
            end,
        )
    end
    x = _component(c, n, r, locals)
    isnothing(x) || return Monomial(x, _entry_expression(n, x), r.uses)
    f = isempty(n.locals) ? n.captured.f : call_reported(n.captured.f, e, locals...)
    l = FactorValue(_with_function(r, f), text(e))
    return Monomial(l, _with_values(n, locals), r.uses)
end

# the value of a factor; a name that is not defined, with a site, may be an operator that was not
# declared
function _constant(n::Factor, e, values)
    return try
        n.value(values)
    catch err
        x = err isa UndefVarError ? _without_site(e, err.var) : nothing
        isnothing(x) && call_reported(() -> throw(err), e)
        fail_resolution(
            "`$(err.var)` is not defined";
            suggestion="if `$x` is an operator, declare it: `$x = …, operator`, or `(X, Y, Z) = spin_matrices, operators`",
        )
    end
end
# `X` when the name `n` that is not defined is `X₁`, `X1`, or the `X` of `X[a]`, and stands in `e`
# as an operator would; the name of an operator has no digit
function _without_site(e, n::Symbol)
    base, i = _numbered(string(n))
    (any(isnumeric, base) || !_stands_in(e, n, isnothing(i))) && return nothing
    return Symbol(base)
end
# whether `n`, or `n[…]`, is in a sum, a product, a power or an adjoint, and not in another call
_stands_in(e, n, indexed) = !indexed && e === n
function _stands_in(e::Expr, n, indexed)
    e.head === :ref && return indexed && e.args[1] === n
    e.head === :call && !(e.args[1] in (:+, :-, :*, :/, :^, :sum, :∑)) && return false
    return any(a -> _stands_in(a, n, indexed), e.args)
end

# `u[3](t)` for `u[2a - 1](t)`
function _entry_expression(f::Factor, x::Entry)
    e = QuantumSyntax.expression(f)
    isempty(f.locals) && return e
    at(a) = a isa Expr && a.head === :ref ? Expr(:ref, a.args[1], x.index) : a
    return e isa Expr && e.head === :call ? Expr(:call, at(e.args[1]), e.args[2]) : at(e)
end

# `u₁(t)`, `u[i](t)`, and `u(t)` or `v` in dimension 1; otherwise `nothing`
function _component(c::Context, f::Factor, r::Resolved, locals)
    isempty(r.captured.sites) && return nothing
    s, e = r.captured.sites[1], r.captured.expr
    x = e isa Expr && e.head === :call && length(e.args) == 2 ? e.args[1] : e
    what, i = meaning_of(c.tab, s.name)
    what in (:control, :variable) || return nothing
    n = c.tab.dims[what]
    if x === s.name
        i == 0 && n > 1 && return nothing
    elseif x isa Expr &&
        x.head === :ref &&
        x.args[1] === s.name &&
        i == 0 &&
        !isnothing(f.index)
        i = call_reported(f.index, e, (_values(f, locals), n))
        i isa Integer || return nothing
        _check_component(e, i, n)
    else
        return nothing
    end
    return Entry(what, Int(i), n)
end

function _check_component(e, i, n)
    1 ≤ i ≤ n && return nothing
    return fail_resolution("`$(text(e))`: $i is outside the components 1:$n")
end

# `v₁`, `v[i]`, or a constant written in this way; `K[i]`, where `i` depends on the problem, is
# an ordinary factor, and so is `v[i]` when `i` is a name of the user, which can change
function _factor(c::Context, n::Placed, locals)
    r, e = _resolve(c, n.factor), QuantumSyntax.expression(n)
    is_of_problem(r) || return _factor(c, n.factor, locals)
    what, i = meaning_of(c.tab, n.name)
    if what === :time && isempty(n.indices)
        return Monomial(Entry(:time, 1, 1), e, r.uses)
    end
    (what === :variable && n.is_static) || return _factor(c, n.factor, locals)
    d = c.tab.dims[what]
    if !isempty(n.indices)
        is = _indices(c, n, locals, d)
        (i == 0 && length(is) == 1 && only(is) isa Integer) ||
            fail_resolution("`$(text(e))` is not a component of the $what")
        i = only(is)
        _check_component(e, i, d)
    end
    i == 0 && d > 1 && fail_resolution("`$(text(e))` is the whole $what, not a number")
    x = Entry(what, Int(i), d)
    return Monomial(x, _entry_expression(n.factor, x), r.uses)
end

function _indices(c::Context, n::Placed, locals, last)
    values = (_values(n.factor, locals), last)
    return Any[call_reported(f, QuantumSyntax.expression(n), values) for f in n.indices]
end

# the value of a coefficient is checked by the model
function _with_function(r::Resolved, f)
    c = r.captured
    captured = Captured(
        c.expr, c.sites, c.thunks, f, c.literal, c.range, c.call, c.undefined
    )
    return Resolved(captured, r.selectors, r.uses, r.dims, r.undefined, r.interior, nothing)
end

# `inside` a product, a sum made of operators and constants only is one operator
function _inside(c::Context, n::Node, locals)
    if !_has_operator(c, n)
        n isa Placed && return [_factor(c, n, locals)]
        n isa Product && return _monomials(c, n, locals)
        f = n isa Factor ? n : n.factor
        isnothing(f) || return [_factor(c, f, locals)]
    end
    return _gathered(c, _monomials(c, n, locals))
end

function _gathered(c::Context, ms)
    (length(ms) == 1 || !all(_is_constant, ms)) && return ms
    P = LocalOperator{ComplexF64}(c.dims, Pair{Vector{Int},Matrix{ComplexF64}}[])
    for m in ms
        z = m.scale * m.unit
        P = isnothing(m.operator) ? P + z : P + z * m.operator
    end
    return [Monomial(P)]
end

_monomials(c::Context, n::Factor, locals) = [_factor(c, n, locals)]

function _monomials(c::Context, n::Placed, locals)
    what, i = meaning_of(c.tab, n.name)
    what === :operator || return [_factor(c, n, locals)]
    e = QuantumSyntax.expression(n)
    if i > 0 || (isempty(n.indices) && _numbered(string(n.name))[2] === 0)
        isempty(n.indices) || fail_resolution(
            "`$(text(e))`: `$(n.name)` is already on a site";
            suggestion="write `*` between two operators",
        )
        _check_not_defined(n, length(c.dims))
        sites = Any[i]
    else
        isempty(n.indices) && _check_names(c, n.factor)
        _check_sites(c, n)
        sites = _indices(c, n, locals, length(c.dims))
    end
    return [Monomial(_place(c, n.name, i, sites, e))]
end

# `n1`, for an operator `n`, when the user has a value with this name; `n₁` is always the operator
function _check_not_defined(n::Placed, p::Int)
    isdigit(last(string(n.name))) || return nothing
    n.name in n.factor.captured.undefined && return nothing
    base, k = _numbered(string(n.name))
    i = k::Int
    1 ≤ i ≤ p || fail_resolution(
        "`$(n.name)` is read as the operator `$base` on the site $i, which does not exist";
        suggestion="write `\$$(n.name)` for the value defined outside the block",
    )
    return fail_resolution(
        "`$(n.name)` is the operator `$base` on the site $i, and also a value defined outside the block";
        suggestion="write `$base$(subscript(i))` or `$base[$i]` for the operator, and `\$$(n.name)` for the value",
    )
end

# the sites are fixed when the block is run
function _check_sites(c::Context, n::Placed)
    e = text(QuantumSyntax.expression(n))
    n.has_end && fail_resolution(
        "`$e`: `end` is not a site"; suggestion="write the number of the site"
    )
    for s in sort!(collect(n.names))
        isnothing(lookup(c.tab, s)) && continue
        fail_resolution(
            "`$e`: the site contains `$s`, a name of the problem";
            suggestion="write `\$$s` for a value of yours with this name",
        )
    end
    return nothing
end

function _place(c::Context, name, i, sites, e)
    all(s -> s isa Integer, sites) ||
        fail_resolution("`$(text(e))`: the sites $(join(sites, ", ")) are not integers")
    p = length(c.dims)
    for s in sites
        1 ≤ s ≤ p && continue
        fail_resolution(
            "`$(text(e))`: there is no site $s: the problem has $p site$(p == 1 ? "" : "s")"
        )
    end
    family = i > 0 ? Symbol(_numbered(string(name))[1]) : name
    return get!(c.placed, (family, sites)) do
        F = OperatorFamily(c.dims, c.sources[family])
        return try
            F[sites...]
        catch err
            err isa IncorrectArgument || rethrow()
            fail_resolution("`$(text(e))`: $(err.msg)"; suggestion=err.suggestion)
        end
    end
end

function _monomials(c::Context, n::Sum, locals)
    out = Monomial[]
    for (positive, t) in n.terms
        ms = _monomials(c, t, locals)
        append!(out, positive ? ms : map(_negative, ms))
    end
    return out
end

function _monomials(c::Context, n::Product, locals)
    out = [Monomial(true)]
    for (multiplies, f) in n.factors
        ms = multiplies ? _inside(c, f, locals) : [_inverse(c, n, f, locals)]
        out = Monomial[a * b for a in out for b in ms]
    end
    return n.positive ? out : map(_negative, out)
end

function _inverse(c::Context, n::Product, f::Node, locals)
    _has_operator(c, f) && fail_resolution(
        "`$(text(n.expr))`: division by an operator, `$(text(QuantumSyntax.expression(f)))`";
        suggestion=_undivided(n.expr),
    )
    out = Monomial(true)
    for m in _inside(c, f, locals)
        isnothing(m.operator) ||
            fail_resolution("`$(text(n.expr))`: division by an operator")
        z = m.scale * m.unit
        iszero(z) && fail_resolution("`$(text(n.expr))`: division by zero")
        x = Monomial(inv(z))
        gs = Pair{Any,Any}[_inverted(g) => Expr(:call, :/, 1, e) for (g, e) in m.factors]
        out = out * Monomial(x.scale, x.unit, gs, m.uses, nothing)
    end
    return out
end

# Julia reads `J/2Z₁*Z₂` as `J/(2Z₁)*Z₂`
function _undivided(e)
    x = _opened(e)
    return x == e ? nothing : "Julia reads `a/2b` as `a/(2b)`: write `$(text(x))`"
end
_opened(e) = e
function _opened(e::Expr)
    args = map(_opened, e.args)
    e.head === :call || return Expr(e.head, args...)
    if args[1] === :/ &&
        args[3] isa Expr &&
        args[3].head === :call &&
        args[3].args[1] === :*
        first, others... = args[3].args[2:end]
        return Expr(:call, :*, Expr(:call, :/, args[2], first), others...)
    elseif args[1] === :* &&
        args[2] isa Expr &&
        args[2].head === :call &&
        args[2].args[1] === :*
        return Expr(:call, :*, args[2].args[2:end]..., args[3:end]...)
    end
    return Expr(:call, args...)
end

# a power or an adjoint without operator: alone, it is a summand without operator, once what it
# contains is checked
function _without_operator(c::Context, n, of::Node, locals)
    isnothing(n.factor) || return [_factor(c, n.factor, locals)]
    _inside(c, of, locals)
    return [Monomial(true)]
end

function _monomials(c::Context, n::Power, locals)
    _has_operator(c, n) || return _without_operator(c, n, n.base, locals)
    k = _factor(c, n.exponent, locals)
    (
        _is_constant(k) &&
        isnothing(k.operator) &&
        k.unit == 1 &&
        isinteger(k.scale) &&
        k.scale ≥ 0
    ) || fail_resolution(
        "`$(text(n.expr))`: the power of an operator is a nonnegative integer"
    )
    base = _inside(c, n.base, locals)
    out = [Monomial(LocalOperator{ComplexF64}(c.dims, [Int[] => ones(ComplexF64, 1, 1)]))]
    for _ in 1:Int(k.scale)
        out = Monomial[a * b for a in out for b in base]
    end
    return _gathered(c, out)
end

function _monomials(c::Context, n::Adjoint, locals)
    _has_operator(c, n) || return _without_operator(c, n, n.of, locals)
    return map(_inside(c, n.of, locals)) do m
        P = isnothing(m.operator) ? nothing : m.operator'
        return Monomial(m.scale, conj(m.unit), m.factors, m.uses, P)
    end
end

function _monomials(c::Context, n::Each, locals)
    _check_ranges(c, n)
    out = Monomial[]
    for values in call_reported(n.iterator, n.expr, locals)
        append!(out, _monomials(c, n.body, values))
    end
    return out
end
function _check_ranges(c::Context, n::Each)
    for s in sort!(collect(n.names))
        isnothing(lookup(c.tab, s)) && continue
        fail_resolution(
            "`$(text(n.expr))`: the range of a sum contains `$s`, a name of the problem";
            suggestion="write `\$$s` for a value of yours with this name",
        )
    end
    return nothing
end

# ---------------------------------------------------------------------------------------
# Summands
# ---------------------------------------------------------------------------------------

# the summands as they are written, each with its monomials: the messages quote them
struct Summand
    node::Node
    monomials::Vector{Monomial}
end

function _summands!(out, c::Context, n::Sum, locals, positive)
    for (p, t) in n.terms
        _summands!(out, c, t, locals, p == positive)
    end
    return out
end
function _summands!(out, c::Context, n::Each, locals, positive)
    _check_ranges(c, n)
    for values in call_reported(n.iterator, n.expr, locals)
        _summands!(out, c, n.body, values, positive)
    end
    return out
end
function _summands!(out, c::Context, n::Node, locals, positive)
    ms = _monomials(c, n, locals)
    for m in ms
        isnothing(m.operator) && fail_resolution(
            "the summand `$(text(QuantumSyntax.expression(n)))` has no operator"
        )
    end
    push!(out, Summand(n, positive ? ms : map(_negative, ms)))
    return out
end

"A term of the Hamiltonian, as given to `hamiltonian_term!`."
struct ParsedTerm
    sites::Vector{Int}
    matrix::Matrix{<:Complex}
    coefficient::Any
    uses::Set{Symbol}
end

# a part of a constant or of another summand, before the test of its matrix
struct Part
    sites::Vector{Int}
    matrix::Matrix{<:Complex}
    norm::Real                  # of the whole operator, for the test
    monomial::Monomial
    node::Node
end
_is_constant(p::Part) = _is_constant(p.monomial)

const _CONTEXT = "hamiltonian"

function _is_hermitian(p::Part)
    return norm(p.matrix - p.matrix') ≤ 100 * eps(real(eltype(p.matrix))) * p.norm
end

"""
$(TYPEDSIGNATURES)

The terms of the Hamiltonian `n`, with the names and the operators of the pre-model, and the
names that it reads and that are not defined.
"""
function hamiltonian_terms_of(pre::PreModel, tab::NameTable, n::Node)
    dims = (tab.state::QuantumState).dims
    c = Context(
        tab,
        dims,
        operator_sources(pre),
        Dict{Any,LocalOperator}(),
        IdDict(),
        Set{Symbol}(),
        "Hamiltonian",
    )
    parts, zeros = Part[], Part[]
    for s in _summands!(Summand[], c, n, (), true), m in s.monomials
        P = m.unit * (m.operator::LocalOperator)
        all(iszero ∘ last, operator_parts(P)) && continue       # an empty sum, for instance
        ps, scale = merged_parts(P, _CONTEXT)
        # a real constant that is zero, as the coupling of two sites without one
        out = iszero(m.scale) ? zeros : parts
        append!(out, (Part(t, M, scale, m, s.node) for (t, M) in ps))
    end
    # a Hamiltonian that is zero keeps its terms
    isempty(parts) && (parts = zeros)
    # the constant summands on the same sites are added when one of them is not Hermitian
    added = Set(p.sites for p in parts if _is_constant(p) && !_is_hermitian(p))
    out, done = ParsedTerm[], Set{Vector{Int}}()
    for p in parts
        if _is_constant(p) && p.sites in added
            p.sites in done && continue
            push!(done, p.sites)
            t = _sum(c, filter(q -> _is_constant(q) && q.sites == p.sites, parts))
            isnothing(t) || push!(out, t)
        else
            _is_hermitian(p) || _not_hermitian(c, p)
            M = hermitian(p.matrix, p.sites, _CONTEXT; scale=p.norm)
            push!(out, ParsedTerm(p.sites, M, _coefficient(p.monomial), p.monomial.uses))
        end
    end
    isempty(out) && fail_resolution(
        "the Hamiltonian `$(text(QuantumSyntax.expression(n)))` has no term"
    )
    return out, c.undefined
end

function _coefficient(m::Monomial)
    a = float(m.scale)
    _is_constant(m) && return a
    es = Any[last(p) for p in m.factors]
    isone(a) || pushfirst!(es, a)
    e = length(es) == 1 ? only(es) : Expr(:call, :*, es...)
    c = Coefficient(a, Tuple(Any[first(p) for p in m.factors]))
    names = Symbol[Symbol(text(_written(f, x))) for (f, x) in m.factors]
    return WrittenCoefficient(c, CoefficientText(Symbol(text(e)), names))
end
# a factor of the denominator is written `1 / x`
_written(@nospecialize(f), x) = x
_written(@nospecialize(::Inverse), x) = x.args[3]

function _sum(c::Context, ps::Vector{Part})
    scales = [p.monomial.scale for p in ps]
    common = allequal(scales)
    M = sum(common ? p.matrix : p.monomial.scale * p.matrix for p in ps)
    size = maximum(common ? p.norm : abs(p.monomial.scale) * p.norm for p in ps)
    norm(M) ≤ 10 * eps(real(eltype(M))) * size && return nothing       # they cancel
    s = first(ps).sites
    norm(M - M') ≤ 100 * eps(real(eltype(M))) * size ||
        _not_hermitian(c, ps[findfirst(!_is_hermitian, ps)])
    a = common ? float(first(scales)) : 1.0
    return ParsedTerm(s, hermitian(M, s, _CONTEXT; scale=size), a, Set{Symbol}())
end

function _not_hermitian(c::Context, p::Part)
    e = QuantumSyntax.expression(p.node)
    return fail_resolution(
        "`$(text(e))`: the matrix on $(_sites_text(p.sites)) is not Hermitian";
        suggestion=_with_adjoint(c, p),
    )
end

# `u₁(t)*(a₁ + a₁')` for `u₁(t)*a₁`, and `u₁(t)*(im*a₁ + (im*a₁)')` for `u₁(t)*im*a₁`
function _with_adjoint(c::Context, p::Part)
    n, M = p.node, p.matrix
    # its sum with its adjoint is zero
    norm(M + M') ≤ 100 * eps(real(eltype(M))) * p.norm &&
        return "it is `im` times a Hermitian matrix: remove the factor `im`, or add one"
    gather = "gather the summand and its adjoint, as in `u(t)*(A + A')`, with a real coefficient"
    n isa Union{Placed,Product} || return gather
    fs = n isa Product ? n.factors : Tuple{Bool,Node}[(true, n)]
    all(first, fs) || return gather
    ops, others = Any[], Any[]
    for (_, f) in fs
        if _has_operator(c, f)
            push!(ops, QuantumSyntax.expression(f))
            continue
        end
        is_complex = _may_be_complex(c, f, p.monomial.unit)
        isnothing(is_complex) && return gather
        if !is_complex
            push!(others, QuantumSyntax.expression(f))
        elseif _is_outside(c, f)
            push!(ops, QuantumSyntax.expression(f))
        else
            return "for a complex coefficient `c` and its conjugate, write `real(c)*(A + A') + imag(c)*im*(A - A')`"
        end
    end
    P = length(ops) == 1 ? only(ops) : Expr(:call, :*, ops...)
    S = Expr(:call, :+, P, Expr(Symbol("'"), P))
    isempty(others) || (S = Expr(:call, :*, others..., S))
    n isa Product && !n.positive && (S = Expr(:call, :-, S))
    return "write `$(text(S))`"
end

# For the suggestions only: whether a factor without operator is complex, or `nothing` when it is
# not known. `unit` is the product of the complex constants of the summand.
function _may_be_complex(c::Context, n::Node, unit)
    _contains(QuantumSyntax.expression(n), (:im, :cis)) && return true
    (isreal(unit) || !_is_outside(c, n)) && return false
    f = _whole(n)
    return if isempty(f.locals)
        !(_constant(f, QuantumSyntax.expression(f), ()) isa Real)
    else
        nothing
    end
end
_contains(e, names) = e in names
_contains(e::Expr, names) = any(a -> _contains(a, names), e.args)

# the node as one factor, or `nothing`, and whether it contains no name of the problem
_whole(n::Factor) = n
_whole(::Product) = nothing
_whole(n::Node) = n.factor
function _is_outside(c::Context, n::Node)
    f = _whole(n)
    return !isnothing(f) && !is_of_problem(_resolve(c, f))
end

# ---------------------------------------------------------------------------------------
# The operator of an expectation
# ---------------------------------------------------------------------------------------

# The operator is read, and checked, once, when the block is run. An argument with other names
# of the problem, or with names that are not defined yet, is an ordinary expression.
function Resolution.prepare(x::OperatorArgument, tab::NameTable, captured::Captured)
    a = tab.state
    a isa QuantumState || return nothing
    is_defined(e) = isdisjoint(setdiff(free_names(e), (:∑,)), captured.undefined)
    is_defined(x.name) && call_reported(x.f, x.name) === expectation || return nothing
    names = sort!(names_of_problem(tab, x.expr))
    ops = filter(n -> meaning_of(tab, n)[1] === :operator, names)
    if isempty(ops)
        isempty(names) && is_defined(x.expr) || return nothing
        F = Expectation(call_reported(x.value, x.expr))
        # a matrix can also be for a part of the state, or for a constant
        reason = x.state === Symbol(name(a)) ? operator_reason(F, a) : nothing
        isnothing(reason) || fail_resolution("`$(text(x.expr))`: $reason")
        return F
    end
    e = text(x.expr)
    others = setdiff(names, ops)
    if !isempty(others)
        # `u` rather than `t` in `u(t)`
        n = argmin(n -> meaning_of(tab, n)[1] === :time, others)
        c = meaning_of(tab, n)[1] === :variable ? n : :c
        fail_resolution(
            "`$e`: the operator of `expectation` contains `$n`, which is not constant";
            suggestion="write the factor" *
                       (c === n ? "" : " `c`") *
                       " before, as in `$c*expectation($(name(a))($(time_variable_name(tab))), $(first(ops)))`",
        )
    end
    return Expectation(_operator(tab, a, x, first(ops)))
end

function _operator(tab::NameTable, a::QuantumState, x::OperatorArgument, n::Symbol)
    sources = only(p for p in tab.parts if p isa OperatorTable).sources
    c = Context(
        tab, a.dims, sources, Dict{Any,LocalOperator}(), IdDict(), Set{Symbol}(), "operator"
    )
    if isnothing(x.node)
        x.expr === n && fail_resolution(
            "the operator `$n` has no site";
            suggestion="write `$(n)₁`, or `$n[a]` for the site `a`",
        )
        fail_resolution(
            "`$(text(x.expr))` is not a sum of products of constants and operators";
            suggestion="write the operator with `+`, `-`, `*`, `/`, `^`, `'` and `∑`",
        )
    end
    m = only(_gathered(c, _monomials(c, x.node, ())))
    return (m.scale * m.unit) * (m.operator::LocalOperator)
end

# the size of a matrix is checked by `prepare` for the whole state, and by each call otherwise
function Resolution.prepared_reason(F::Expectation, a::QuantumState)
    return F.operator isa LocalOperator ? operator_reason(F, a) : nothing
end

"The value of a factor that must be constant, as the `-im` of the equation, or `nothing`."
function factor_value(tab::NameTable, n::Factor)
    r = resolve(tab, n.captured)
    is_of_problem(r) && return nothing
    v = call_reported(n.value, QuantumSyntax.expression(n), ())
    return v isa Number ? v : nothing
end

end # module
