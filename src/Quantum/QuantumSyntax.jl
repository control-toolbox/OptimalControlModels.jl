"""
Syntax of the quantum problems, read when a block is expanded: complex sets, operators,
functionals, and the tree of a Hamiltonian. It adds to the statements of `Syntax` the roles

  - `:quantum_state` (`name`, `components`, `parts = (shape, dimensions...)`, where `shape` is a
    quoted symbol or the number of states);
  - `:operators` (`name` is the word used, `components` the names, `parts = (source,)`);
  - `:unit_equation`, an `:equation` whose derivative has a factor, `im * U̇(t) == H * U(t)`: its
    `parts` are the two sides (`nothing` on the left for `im * ∂(U)(t)`) and the form.

An `:equation` that can be a Schrödinger equation has a `SchrodingerForm` after its two sides.
"""
module QuantumSyntax

using DocStringExtensions: TYPEDEF, TYPEDFIELDS
using ..Syntax: Syntax, Captured, Derivative, Site
using ..Syntax:
    Capture,
    Constant,
    DERIVATIVES,
    Draft,
    Reader,
    StateFinal,
    StateInterior,
    Variable,
    base_name,
    capture_expr,
    close_end,
    read_components,
    derivative_of,
    explicit_keyword,
    fail_syntax,
    is_role_word,
    is_call,
    no_interpolation,
    open_end,
    show_interpolated,
    slot!,
    small!,
    strip_expr,
    strip_block,
    word_after,
    bound_names,
    free_names,
    substitute,
    superscript_dimension,
    text,
    walk
using ..Syntax:
    Syntax,
    bind,
    is_role,
    read_argument,
    read_call,
    read_dynamics,
    read_equation,
    read_role,
    read_space,
    value

export SchrodingerForm, FunctionalCall, OperatorArgument, OnePoint
export Node, Factor, Placed, Sum, Product, Power, Adjoint, Each

const COMPLEX_SETS = ('C', 'ℂ')
const SUMS = (:∑, :sum)
const OperatorRole = Union{Val{:operator},Val{:operators}}

"Arguments of a function of the state at one instant."
struct OnePoint{Q,V}
    q::Q
    v::V
end
@inline Syntax.value(::Variable, z::OnePoint) = z.v
@inline Syntax.value(::Union{StateFinal,StateInterior}, z::OnePoint) = z.q

# ---------------------------------------------------------------------------------------
# Functionals
# ---------------------------------------------------------------------------------------

"""
$(TYPEDEF)

A call that can be read as a functional of the state.

$(TYPEDFIELDS)
"""
struct FunctionalCall
    "name of the function"
    name::Symbol
    "position of the site of the state"
    site::Int
    "the other arguments, as a tuple expression"
    expr::Any
    "function that gives `(f, arguments, keywords)`"
    value::Any
end

function Syntax.bind(c::FunctionalCall, fs, missing)
    return FunctionalCall(c.name, c.site, c.expr, bind(c.value, fs, missing))
end

const FunctionalName = Union{
    Val{:gate_infidelity},Val{:transfer_infidelity},Val{:expectation}
}

# `gate_infidelity(x(a), V; phase)`
function Syntax.read_call(::FunctionalName, e, c::Capture, functions, show)
    f = e.args[1]
    n = f isa Symbol ? f : f.args[2].value
    is_keyword(a) = a isa Expr && a.head in (:parameters, :kw)
    args = filter(!is_keyword, e.args[2:end])
    length(args) == 2 || return nothing
    x, others = args[1], Any[args[2]]
    (x isa Expr && x.head === :call && length(x.args) == 2 && x.args[1] isa Symbol) ||
        return nothing
    k = findfirst(c.sites) do s
        return s.kind === :call &&
               s.name === x.args[1] &&
               s.arg == x.args[2] &&
               s.indices == 0
    end
    isnothing(k) && return nothing
    kws = Any[]
    for a in filter(is_keyword, e.args[2:end])
        append!(kws, a.head === :parameters ? map(explicit_keyword, a.args) : Any[a])
    end
    keywords = Expr(:tuple, Expr(:parameters, kws...))
    value = small!(functions, Expr(:tuple, f, Expr(:tuple, others...), keywords))
    return FunctionalCall(
        n, k, show(Expr(:tuple, others..., map(a -> a.args[end], kws)...)), value
    )
end

# ---------------------------------------------------------------------------------------
# Declarations
# ---------------------------------------------------------------------------------------

_is_complex(e) = false
_is_complex(e::Symbol) = first(string(e)) in COMPLEX_SETS && _is_complex_power(e)
function _is_complex_power(e::Symbol)
    return length(string(e)) == 1 || !isnothing(superscript_dimension(e, COMPLEX_SETS))
end
function _is_complex(e::Expr)
    e.head === :call || return false
    e.args[1] === :⊗ && return any(_is_complex, e.args[2:end])
    return e.args[1] in (:^, :L) && length(e.args) > 1 && _is_complex(e.args[2])
end

# `L(space)`, `space^k` or `space`
function Syntax.read_space(
    ::Union{Val{:C},Val{:ℂ}}, r::Reader, name, membership, role, replace; given::Bool
)
    set = membership.args[3]
    _is_complex(set) || return nothing
    role === :state || fail_syntax(
        "`$(text(set))` is a complex set, and the $role is real";
        suggestion=if role === :time
            "write `$name ∈ [t0, tf], time`"
        else
            "write `R^n`"
        end,
    )
    return _quantum_state(r, name, membership, replace; given)
end

function Syntax.read_space(
    ::Val{:Complex}, r::Reader, name, membership, role, replace; given::Bool
)
    return _bad_space(membership.args[3])
end

function _quantum_state(r::Reader, name, membership, replace; given)
    set = membership.args[3]
    space, shape = set, QuoteNode(:state)
    if is_call(set, :L)
        length(set.args) == 2 || _bad_space(set)
        space, shape = set.args[2], QuoteNode(:propagator)
    elseif is_call(set, :^) && length(set.args) == 3 && !_is_line(set.args[2])
        space, shape = set.args[2], capture_expr(r, substitute(set.args[3], r.aliases))
    end
    dims = Any[]
    _spaces!(dims, space, set)
    comps = given ? read_components(r, membership) : Symbol[]
    parts = Any[shape, (capture_expr(r, substitute(d, r.aliases)) for d in dims)...]
    return Draft(:quantum_state; name, components=comps, parts, replace)
end

_is_line(e) = e in (:C, :ℂ)

# the dimensions of the sites: integers, or expressions whose value is an integer or a vector
function _spaces!(dims, e, set)
    if _is_line(e)
        push!(dims, 1)
    elseif is_call(e, :⊗)
        foreach(a -> _spaces!(dims, a, set), e.args[2:end])
    elseif is_call(e, :^) && length(e.args) == 3 && _is_line(e.args[2])
        is_call(e.args[3], :×) && _bad_space(set)
        push!(dims, e.args[3])
    else
        d = e isa Symbol ? superscript_dimension(e, COMPLEX_SETS) : nothing
        isnothing(d) && _bad_space(set)
        push!(dims, d)
    end
    return dims
end
function _bad_space(set)
    return fail_syntax(
        "the set `$(text(set))` is not understood";
        suggestion="write `C² ⊗ C²` or `C^[2, 2]` for a state, `L(C² ⊗ C²)` for a propagator, `(C² ⊗ C²)^k` for `k` states",
    )
end

# `(X, Y, Z) = spin_matrices, operators`
Syntax.is_role(::OperatorRole) = true
function Syntax.read_role(::OperatorRole, r::Reader, a, t)
    word = word_after(is_role_word, t)
    marks = t.args[2:end]
    replace = length(marks) == 2 && marks[2] === :replace
    (marks[1] === word && (length(marks) == 1 || replace)) || fail_syntax(
        "`$(join(text.(marks), ", "))` is not understood after the source of an operator";
        suggestion="write `Z = e, operator`, and possibly `replace`; `\$$word` is a value defined outside the block",
    )
    names = a isa Expr && a.head === :tuple ? a.args : Any[a]
    all(n -> n isa Symbol, names) ||
        fail_syntax("`$(text(a))` is not the name of an operator")
    no_interpolation(r, "the name of an operator", names...)
    source = substitute(t.args[1], r.aliases)
    draft = Draft(
        :operators;
        name=word,
        components=Symbol[names...],
        parts=Any[capture_expr(r, source)],
        replace,
    )
    return draft, Expr(:(=), a, Expr(:tuple, source, marks...))
end

# ---------------------------------------------------------------------------------------
# Hamiltonians
# ---------------------------------------------------------------------------------------

# When a block is expanded, nothing says which names are operators. A Hamiltonian is thus kept
# as a tree of sums and products. Only its leaves are captured: the algebra of the operators is
# done by compiled code of OCM, since a function for each node would be long to compile.

"A node of a Hamiltonian."
abstract type Node end

"""
$(TYPEDEF)

An expression without operator, or that cannot be opened.

$(TYPEDFIELDS)
"""
struct Factor <: Node
    "the expression; its function is `locals -> f` inside a sum"
    captured::Captured
    "function that evaluates it as an expression of the user, for the values of the local names"
    value::Any
    "local names of the sums around, in the order of their values; empty for a number"
    locals::Vector{Symbol}
    "function that evaluates `i` in `u[i](t)`, when only the local names can change it"
    index::Any
end

"`Z₁`, `Z[a]`, `W[a, b]`, or a constant or variable written in this way."
struct Placed <: Node
    "name"
    name::Symbol
    "functions that evaluate the indices, for the local names and the value of `end`"
    indices::Vector{Any}
    "names in the indices, except the local ones"
    names::Set{Symbol}
    "whether only the local names can change the indices"
    is_static::Bool
    "whether `end` or `begin` is in the indices"
    has_end::Bool
    "the same, read as a factor without operator; it has a function when it is not static"
    factor::Factor
end

"A sum, with the signs of its terms."
struct Sum <: Node
    expr::Any
    terms::Vector{Tuple{Bool,Node}}         # (positive, term)
    "the whole, as a factor without operator, or `nothing` when it is not inside a product"
    factor::Union{Nothing,Factor}
end

"A product, with its sign."
struct Product <: Node
    expr::Any
    positive::Bool
    factors::Vector{Tuple{Bool,Node}}       # (whether it multiplies, factor)
end

"A power with a constant exponent."
struct Power <: Node
    expr::Any
    base::Node
    exponent::Factor
    factor::Union{Nothing,Factor}
end

"An adjoint."
struct Adjoint <: Node
    expr::Any
    of::Node
    factor::Union{Nothing,Factor}
end

"A sum over a generator."
struct Each <: Node
    expr::Any
    "function that gives the values of the local names, for those of the sums around"
    iterator::Any
    "names in the ranges and in the conditions"
    names::Set{Symbol}
    body::Node
    factor::Union{Nothing,Factor}
end

expression(n::Node) = n.expr
expression(n::Factor) = n.captured.expr
expression(n::Placed) = n.factor.captured.expr

"""
$(TYPEDEF)

An equation `first * hamiltonian * last`, whose left-hand side is the derivative, possibly
with a factor `unit`.

$(TYPEDFIELDS)
"""
struct SchrodingerForm
    "derivative on the left"
    derivative::Derivative
    "the factor of the derivative, or `nothing`"
    unit::Union{Nothing,Factor}
    "the first factor on the right, `nothing` when there is a `unit`"
    first::Union{Nothing,Factor}
    "the factors between, or `nothing`"
    hamiltonian::Union{Nothing,Node}
    "the last factor"
    last::Captured
end

function Syntax.bind(f::Factor, fs, missing)
    c, v, i = (bind(x, fs, missing) for x in (f.captured, f.value, f.index))
    return Factor(c, v, f.locals, i)
end
function Syntax.bind(n::Placed, fs, missing)
    indices = Any[bind(i, fs, missing) for i in n.indices]
    return Placed(
        n.name, indices, n.names, n.is_static, n.has_end, bind(n.factor, fs, missing)
    )
end
_bind_all(xs, fs, missing) = Tuple{Bool,Node}[(b, bind(x, fs, missing)) for (b, x) in xs]
function Syntax.bind(n::Sum, fs, missing)
    return Sum(n.expr, _bind_all(n.terms, fs, missing), bind(n.factor, fs, missing))
end
function Syntax.bind(n::Product, fs, missing)
    return Product(n.expr, n.positive, _bind_all(n.factors, fs, missing))
end
function Syntax.bind(n::Power, fs, missing)
    b, e, f = (bind(x, fs, missing) for x in (n.base, n.exponent, n.factor))
    return Power(n.expr, b, e, f)
end
function Syntax.bind(n::Adjoint, fs, missing)
    return Adjoint(n.expr, bind(n.of, fs, missing), bind(n.factor, fs, missing))
end
function Syntax.bind(n::Each, fs, missing)
    it, b, f = (bind(x, fs, missing) for x in (n.iterator, n.body, n.factor))
    return Each(n.expr, it, n.names, b, f)
end
function Syntax.bind(s::SchrodingerForm, fs, missing)
    return SchrodingerForm(
        (bind(getfield(s, f), fs, missing) for f in fieldnames(SchrodingerForm))...
    )
end

_shown(r::Reader, e) = strip_expr(show_interpolated(r, e))

# `∑` is the sum of Julia
_julia_sums(e) = e
function _julia_sums(e::Expr)
    e.head in (:quote, :inert) && return e
    args = map(_julia_sums, e.args)
    _is_sum(e) && (args[1] = GlobalRef(Base, :sum))
    return Expr(e.head, args...)
end
function _is_sum(e)
    return is_call(e, SUMS) &&
           length(e.args) == 2 &&
           e.args[2] isa Expr &&
           e.args[2].head in (:generator, :flatten)
end

# `e` where the local names have the values `n`, the argument of the function `small`
function _with_locals(r::Reader, e, locals)
    isempty(locals) && return e
    values = Expr(:(=), Expr(:tuple, locals...), r.functions.n)
    return Expr(:let, Expr(:block, values), e)
end

# an index, for `n = (values of the local names, value of end)`
function _index!(r::Reader, i, locals)
    i isa Number && return small!(r.functions, i)
    e = close_end(i, :($(r.functions.n)[2]))
    isempty(locals) && return small!(r.functions, e)
    values = Expr(:(=), Expr(:tuple, locals...), :($(r.functions.n)[1]))
    return small!(r.functions, Expr(:let, Expr(:block, values), e))
end

# whether an index can be read when the block is run: no name of the user, which can change
_is_static(e, locals) = e isa Integer || e === :end || e === :begin || e in locals
function _is_static(e::Expr, locals)
    return is_call(e, (:+, :-, :*, :÷, :div, :mod, :mod1)) &&
           all(a -> _is_static(a, locals), e.args[2:end])
end

# The same factor is captured once: the terms that share it have functions of the same type.
# What reads one component, `v₁` or `v[i]`, needs no function (`has_function=false`).
function _factor(r::Reader, e, locals, has_function=true)
    return get!(r.functions.known, (e, locals, has_function)) do
        interpolated = Set{Symbol}(first(p) for p in r.interpolated)
        x = _julia_sums(e)
        c = Capture(r.functions, interpolated)
        body = walk(c, x, union(interpolated, locals), nothing)
        f = if e isa Number
            Constant(e)
        elseif has_function
            code = Expr(:->, Expr(:tuple, c.S, c.z), Expr(:block, r.line, body))
            isempty(locals) || (code = Expr(:->, Expr(:tuple, locals...), code))
            slot!(r.functions, code)
        end
        sites = map(c.sites) do s
            s.kind === :group || push!(r.functions.names, s.name)
            return Site(s; arg=_shown(r, s.arg), row=_shown(r, s.row))
        end
        captured = Captured(
            _shown(r, e), sites, c.thunks, f, false, nothing, nothing, Set{Symbol}()
        )
        value = e isa Number ? f : small!(r.functions, _with_locals(r, x, locals))
        index = nothing
        if e isa Expr && e.head === :call && length(e.args) == 2
            x = e.args[1]
            if base_name(x) isa Symbol &&
                length(x.args) == 2 &&
                _is_static(x.args[2], locals)
                index = _index!(r, x.args[2], locals)
            end
        end
        names = e isa Number ? Symbol[] : collect(Symbol, locals)
        return Factor(captured, value, names, index)
    end
end

_ends_with_digit(e::Symbol) = isnumeric(last(string(e)))

# whether an operator can stand in a sum or a product of `e`
_may_have_operator(e, locals) = false
_may_have_operator(e::Symbol, locals) = !(e in locals) && _ends_with_digit(e)
function _may_have_operator(e::Expr, locals)
    b = base_name(e)
    b isa Symbol && return !(b in locals)
    _is_sum(e) && return _may_have_operator(_body(e.args[2]), locals)
    return _is_opened(e) && any(a -> _may_have_operator(a, locals), _operands(e))
end
function _is_opened(e::Expr)
    return is_call(e, (:+, :-, :*, :/)) ||
           (is_call(e, :^) && length(e.args) == 3) ||
           e.head === Symbol("'") ||
           e.head === :block
end
_operands(e::Expr) = e.head === :call ? e.args[2:end] : e.args

# the innermost expression of a generator with one or several `for`
_body(g) = g.head === :flatten ? _body(g.args[1].args[1]) : g.args[1]
function _with_body(g, e)
    g.head === :generator && return Expr(:generator, e, g.args[2:end]...)
    outer = g.args[1]
    return Expr(
        :flatten, Expr(:generator, _with_body(outer.args[1], e), outer.args[2:end]...)
    )
end
function _generator_names!(out, g)
    if g.head === :flatten
        _generator_names!(out, g.args[1])
        _generator_names!(out, g.args[1].args[1])
        return out
    end
    for s in g.args[2:end]
        for i in (s.head === :filter ? s.args[2:end] : (s,))
            foreach(n -> n in out || push!(out, n), sort!(collect(bound_names(i.args[1]))))
        end
    end
    return out
end

# the tree of `e`; `inside` a product, a sum can also be a factor without operator
function _node(r::Reader, e, locals, inside::Bool)
    e isa Expr && e.head === :block && (e = strip_expr(e))
    _may_have_operator(e, locals) || return _factor(r, e, locals)
    if e isa Symbol || base_name(e) isa Symbol
        idx = e isa Symbol ? Any[] : e.args[2:end]
        values = Any[_index!(r, i, locals) for i in idx]
        names = mapreduce(free_names, union, idx; init=Set{Symbol}())
        setdiff!(names, locals, (:end, :begin))
        static = all(i -> _is_static(i, locals), idx)
        factor = _factor(r, e, locals, !static)
        name = e isa Symbol ? e : base_name(e)
        return Placed(name, values, names, static, any(open_end, idx), factor)
    end
    shown = _shown(r, e)
    whole() = inside ? _factor(r, e, locals) : nothing
    if is_call(e, (:+, :-)) && !_is_negation(e)
        terms = Tuple{Bool,Node}[]
        _sum!(terms, r, e, locals, inside, true)
        return Sum(shown, terms, whole())
    elseif _is_negation(e) && _is_sum_of_terms(strip_expr(e.args[2]))
        terms = Tuple{Bool,Node}[]
        _sum!(terms, r, e.args[2], locals, inside, false)
        return Sum(shown, terms, whole())
    elseif is_call(e, (:*, :/)) || _is_negation(e)
        factors = Tuple{Bool,Node}[]
        positive = _product!(factors, r, e, locals, true)
        return Product(shown, positive, factors)
    elseif is_call(e, :^)
        base = _node(r, e.args[2], locals, true)
        return Power(shown, base, _factor(r, e.args[3], locals), whole())
    elseif e.head === Symbol("'")
        return Adjoint(shown, _node(r, e.args[1], locals, true), whole())
    end
    g = e.args[2]
    new = filter!(!=(:_), _generator_names!(Symbol[], g))
    inner = Symbol[setdiff(locals, new); new]
    names = setdiff(free_names(_with_body(g, nothing)), locals)
    list = Expr(:comprehension, _with_body(g, Expr(:tuple, inner...)))
    iterator = small!(r.functions, _with_locals(r, list, locals))
    return Each(shown, iterator, names, _node(r, _body(g), inner, inside), whole())
end

_is_negation(e) = is_call(e, :-) && length(e.args) == 2
_is_sum_of_terms(e) = is_call(e, (:+, :-)) && !_is_negation(e)

function _sum!(terms, r, e, locals, inside, positive)
    e isa Expr && e.head === :block && (e = strip_expr(e))
    if _is_sum_of_terms(e)
        for (k, a) in enumerate(e.args[2:end])
            p = e.args[1] === :- && k == 2 ? !positive : positive
            _sum!(terms, r, a, locals, inside, p)
        end
    elseif _is_negation(e)
        _sum!(terms, r, e.args[2], locals, inside, !positive)
    else
        push!(terms, (positive, _node(r, e, locals, inside)))
    end
    return nothing
end

# returns the sign
function _product!(factors, r, e, locals, multiplies)
    e isa Expr && e.head === :block && (e = strip_expr(e))
    if is_call(e, :*)
        signs = map(a -> _product!(factors, r, a, locals, multiplies), e.args[2:end])
        return iseven(count(!, signs))
    elseif is_call(e, :/) && length(e.args) == 3
        sign = _product!(factors, r, e.args[2], locals, multiplies)
        # the denominator is kept whole
        push!(factors, (!multiplies, _node(r, e.args[3], locals, true)))
        return sign
    elseif _is_negation(e) && !_is_sum_of_terms(strip_expr(e.args[2]))
        return !_product!(factors, r, e.args[2], locals, multiplies)
    end
    push!(factors, (multiplies, _node(r, e, locals, true)))
    return true
end

"""
$(TYPEDEF)

The second argument of `expectation`, which can be written with the operators of the block.

$(TYPEDFIELDS)
"""
struct OperatorArgument
    "the name in the first argument, when it can be the whole state"
    state::Union{Nothing,Symbol}
    "the argument"
    expr::Any
    "the function, as written"
    name::Any
    "function that gives the function called"
    f::Any
    "function that evaluates the argument as an expression of the user"
    value::Any
    "its tree, or `nothing` when no operator can stand in it"
    node::Union{Nothing,Node}
end
function Syntax.bind(a::OperatorArgument, fs, missing)
    f, v, n = (bind(x, fs, missing) for x in (a.f, a.value, a.node))
    return OperatorArgument(a.state, a.expr, a.name, f, v, n)
end

function Syntax.read_argument(::Val{:expectation}, r::Reader, f, args, bound)
    a, x = args[end], args[1]
    # `ψ(t)`, or `ψ` in a group
    x = x isa Expr && x.head === :call ? x.args[1] : x
    x = x isa Symbol && !(x in bound) ? x : nothing
    node = _may_have_operator(a, Symbol[]) ? _node(r, a, Symbol[], true) : nothing
    value = small!(r.functions, _julia_sums(a))
    return OperatorArgument(x, _shown(r, a), f, small!(r.functions, f), value, node)
end

function Syntax.read_dynamics(::Val{:*}, r::Reader, d::Derivative, right)
    return _schrodinger(r, d, nothing, right)
end

# `d(t) == first * h * last`, or `unit * d(t) == h * last`: the form, or nothing in a vector
function _schrodinger(r::Reader, d::Derivative, unit, right)
    (is_call(right, :*) && length(right.args) ≥ 3) || return Any[]
    args = right.args[2:end]
    x = args[end]
    (x isa Expr && x.head === :call && length(x.args) == 2) || return Any[]
    constant(a) = isnothing(a) ? nothing : _factor(r, a, Symbol[])
    one = isnothing(unit) ? args[1] : nothing
    between = args[(isnothing(unit) ? 2 : 1):(end - 1)]
    h = if isempty(between)
        nothing
    else
        e = length(between) == 1 ? only(between) : Expr(:call, :*, between...)
        _node(r, e, Symbol[], false)
    end
    return Any[SchrodingerForm(d, constant(unit), constant(one), h, capture_expr(r, x))]
end

# `im * U̇(t) == H * U(t)`
function Syntax.read_equation(::Val{:*}, r::Reader, written, x, label, replace)
    l = written.args[2]
    length(l.args) ≥ 3 || return nothing
    d = l.args[end]
    unit = length(l.args) == 3 ? l.args[2] : Expr(:call, l.args[1:(end - 1)]...)
    is_explicit = d isa Expr && d.head === :call && is_call(d.args[1], DERIVATIVES)
    d = derivative_of(r, d)
    isnothing(d) && return nothing
    form = _schrodinger(r, d, substitute(unit, r.aliases), strip_block(x.args[3]))
    isempty(form) && return nothing
    # `im * ∂(U)(t)` is nothing else
    left = is_explicit ? nothing : capture_expr(r, x.args[2])
    parts = Any[left, capture_expr(r, x.args[3]), form...]
    return Draft(:unit_equation; parts, label, replace)
end

end # module
