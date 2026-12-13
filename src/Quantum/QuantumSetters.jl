"""
Setters of the quantum problems: the state on a product of sites, its initial value, the
operators and the terms of the Hamiltonian.
"""
module QuantumSetters

using DocStringExtensions: TYPEDEF, TYPEDFIELDS, TYPEDSIGNATURES
using LinearAlgebra: UniformScaling, norm
using ..Basics
using ..Arguments
using ..Dynamics
using ..Operators
using ..Operators:
    Component, _check_dimensions, _check_sites, _check_size, _embed, _list, _sites
using ..Schrodinger
using ..Schrodinger:
    WrittenCoefficient, check_norms, hermitian, initial_issues, terms_issues
using ..Models: Models, dynamics_setter, state_issues
using ..PreModels
using ..PreModels: AbstractPart, check_declared, check_name, check_once, check_new_names
using ..PreModels: PreModels, cost_suggestion, is_part, part_issues, part_names
using ..Arguments: implicit_names
using OrderedCollections: OrderedDict

export quantum_state!, initial_state!, remove_initial_state!, operator!, remove_operator!
export hamiltonian_term!, update_hamiltonian_term!, remove_hamiltonian_term!

# ---------------------------------------------------------------------------------------
# Parts of the pre-model
# ---------------------------------------------------------------------------------------

"""
$(TYPEDEF)

The operators of a quantum problem, the part `:operators` of a pre-model, absent when there is
none.

$(TYPEDFIELDS)
"""
struct OperatorTable <: AbstractPart
    "for each name, a matrix or a function of the dimension"
    sources::OrderedDict{Symbol,Any}
end

_copy_source(f) = f
_copy_source(M::AbstractMatrix) = copy(M)
function copy_operators(ops::OrderedDict{Symbol,Any})
    return OrderedDict{Symbol,Any}(k => _copy_source(f) for (k, f) in ops)
end

Base.copy(t::OperatorTable) = OperatorTable(copy_operators(t.sources))
# as `hash`, also for 0.0 and -0.0, and for NaN
function Base.:(==)(a::OperatorTable, b::OperatorTable)
    return isequal(collect(a.sources), collect(b.sources))
end
Base.hash(t::OperatorTable, h::UInt) = hash(collect(t.sources), hash(:OperatorTable, h))

"The operators of a pre-model, by name: its own, not a copy."
function operator_sources(pre::PreModel)
    t = get(pre.parts, :operators, nothing)
    return isnothing(t) ? OrderedDict{Symbol,Any}() : (t::OperatorTable).sources
end

"The initial value declared in a pre-model, or `nothing`."
function declared_initial_state(pre::PreModel)
    return get(pre.parts, :initial_state, nothing)::Union{Nothing,FixedInitialState}
end

PreModels.is_part(::Union{Val{:operators},Val{:initial_state}}, ::QuantumState) = true

function PreModels.part_names(t::OperatorTable)
    return [string(k) => "operator $k" for k in keys(t.sources)]
end

# the sites are needed to check what is given
function _quantum_state(pre::PreModel, setter::String)
    a = pre.state
    a isa QuantumState && return a
    return throw(
        PreconditionError(
            if isnothing(a)
                "the state must be declared before this call (it gives the sites)"
            else
                "the state is real, and this call needs a quantum state"
            end;
            suggestion=if isnothing(a)
                "call quantum_state! first"
            else
                "declare it with quantum_state!(...; replace=true)"
            end,
            context=setter,
        ),
    )
end

# ---------------------------------------------------------------------------------------
# State
# ---------------------------------------------------------------------------------------

function _site_dimensions(dims, setter)
    (dims isa Union{Tuple,AbstractVector} && all(d -> d isa Integer, dims)) || throw(
        IncorrectArgument(
            "the dimensions of the sites must be a collection of integers, got $(repr(dims))";
            suggestion=dims isa Integer ? "write [$dims] for one site" : "write [2, 2]",
            context=setter,
        ),
    )
    d = Int[x for x in dims]
    _check_dimensions(d, setter)
    n = 1
    for x in d
        n, overflow = Base.mul_with_overflow(n, x)
        overflow && throw(
            IncorrectArgument(
                "the dimension of the space, the product of those of the $(length(d)) sites, overflows $Int";
                suggestion="give sites of smaller dimensions",
                context=setter,
            ),
        )
    end
    return d
end

# the shape, and the number of columns
function _shape(shape, count, n, setter)
    _is_count(count) || throw(
        IncorrectArgument(
            "the number of states is $(repr(count))";
            got=repr(count),
            expected="an integer, at least 1",
            suggestion="give count as an integer, at least 1",
            context=setter,
        ),
    )
    S, k = if shape === :propagator
        :propagator, n
    elseif shape === :state
        :state, 1
    elseif shape === :states
        isnothing(count) && throw(
            IncorrectArgument(
                "the shape of the state is :states, without the number of states";
                suggestion="give it with count, or as the shape itself: quantum_state!(pre, dims, 4)",
                context=setter,
            ),
        )
        :states, Int(count)
    elseif !isnothing(shape) && _is_count(shape)
        :states, Int(shape)
    else
        throw(
            IncorrectArgument(
                "the shape of the state is $(repr(shape))";
                suggestion="use :propagator, :state, a number of states, at least 1, or :states with count",
                context=setter,
            ),
        )
    end
    isnothing(count) ||
        count == k ||
        throw(
            IncorrectArgument(
                "count is $count, and a state of shape $(repr(shape)) has $k column$(k == 1 ? "" : "s")";
                got="$count",
                expected="$k",
                suggestion="remove count, which is for the shape :states",
                context=setter,
            ),
        )
    return S, k
end
_is_count(k) = isnothing(k) || (k isa Integer && !(k isa Bool) && k ≥ 1)

"""
    quantum_state!(pre, dims, shape, name="q", components; count, replace=false)

Declare the state of a quantum problem, on sites of dimensions `dims`, for instance `[2, 2]`.
With ``n = \\prod_a d_a``, the state is a complex array: a matrix ``n \\times n`` for the shape
`:propagator`, a vector of length ``n`` for `:state`, and a matrix ``n \\times k`` when the
shape is an integer ``k``, or `:states` with `count=k`. With the other shapes, `count` can be
left out. The getters `state_shape` and `state_count` give values for `shape` and `count`. Only
the entries of a vector have names, `components`, by default `q₁`, …, `qₙ`.

This setter and `state!` declare the same part of the problem: `build` returns a `quModel`
after `quantum_state!`, and a `Model` after `state!`.
"""
function quantum_state!(
    pre::PreModel,
    dims,
    shape,
    name::Union{String,Symbol}="q",
    components=nothing;
    count=nothing,
    replace::Bool=false,
)
    setter = "quantum_state!"
    check_once(pre, :state, replace, setter)
    d = _site_dimensions(dims, setter)
    n = prod(d)
    S, k = _shape(shape, count, n, setter)
    nm = string(name)
    check_name(nm, "state", setter)
    a = QuantumState{S}(nm, d, k, _entries(components, S, nm, n, setter))
    check_new_names(pre, argument_names(a), :state, setter)
    for k in keys(pre.extensions)
        is_part(Val(k), a) && throw(
            IncorrectArgument(
                "the key :$k of an extension argument is that of a part of the quantum problems";
                suggestion="declare this argument with another key",
                context=setter,
            ),
        )
    end
    taken = implicit_names(a, first.(declared_names(pre; except=:state)))
    isempty(taken) || throw(
        IncorrectArgument(
            "name \"$(first(taken))\" is already used, and is the default name of an entry of the state";
            suggestion="choose another name",
            context=setter,
        ),
    )
    pre.state = a
    return nothing
end

_entries(::Nothing, S, nm, n, setter) = nothing
function _entries(components, S, nm, n, setter)
    S === :state || throw(
        IncorrectArgument(
            "names are given for the entries of a matrix";
            suggestion="only the entries of a vector (shape :state) have names",
            context=setter,
        ),
    )
    components isa Union{AbstractVector,Tuple} || throw(
        IncorrectArgument(
            "the names of the entries must be a vector or a tuple of names, got a $(typeof(components))";
            suggestion="write [\"a\", \"b\"], not \"ab\"",
            context=setter,
        ),
    )
    e = String[string(c) for c in components]
    foreach(c -> check_name(c, "entry of the state", setter), e)
    length(e) == n || throw(
        IncorrectArgument(
            "$(length(e)) names are given for the $n entries of the state";
            suggestion="give one name per entry",
            context=setter,
        ),
    )
    # the default names are not stored
    return all(i -> e[i] == string(nm, Arguments.subscript(i)), 1:n) ? nothing : e
end

# ---------------------------------------------------------------------------------------
# Initial value
# ---------------------------------------------------------------------------------------

"""
$(TYPEDSIGNATURES)

Declare the initial value of a quantum state: an array with the size of the state, whose
columns have norm 1 to rounding. They need not be orthogonal. `I` is accepted for a
propagator, and is its default. Requires `quantum_state!`.
"""
function initial_state!(pre::PreModel, E; replace::Bool=false)
    setter = "initial_state!"
    a = _quantum_state(pre, setter)
    check_once(pre, :initial_state, replace, setter)
    V = _initial_array(E, setter)
    issues = initial_issues(V, a)
    isempty(issues) || throw(
        IncorrectArgument(
            only(issues).reason; suggestion=only(issues).suggestion, context=setter
        ),
    )
    E0 = V.value
    E0 isa Array && check_norms(E0, "the initial state", setter)
    pre.parts[:initial_state] = V
    return nothing
end

"""
$(TYPEDSIGNATURES)

Remove the initial value of the state. That of a propagator is then the identity, its default;
the other shapes of a quantum state need a new one.
"""
function remove_initial_state!(pre::PreModel)
    check_declared(pre, :initial_state, "remove_initial_state!")
    delete!(pre.parts, :initial_state)
    return nothing
end

function _initial_array(E::UniformScaling, setter)
    isone(E.λ) || throw(
        IncorrectArgument(
            "the initial state is $(E.λ) times the identity";
            suggestion="give `I`, or a matrix",
            context=setter,
        ),
    )
    return FixedInitialState(UniformScaling(true))
end
function _initial_array(E::AbstractVecOrMat{<:Number}, setter)
    C = complex(float(eltype(E)))
    return FixedInitialState(Array{C}(E) .+ zero(C))        # no -0.0, as for the terms
end
function _initial_array(E, setter)
    return throw(
        IncorrectArgument(
            "the initial state must be a vector or a matrix of numbers, got a $(typeof(E))";
            got="a $(typeof(E))",
            suggestion="give the initial state as a vector or a matrix of numbers",
            context=setter,
        ),
    )
end

# ---------------------------------------------------------------------------------------
# Operators
# ---------------------------------------------------------------------------------------

function _check_operator_name(nm::Symbol, setter)
    s = string(nm)
    check_name(s, "operator", setter)
    # a reserved word is an identifier, but is not read as a name
    is_name = Base.isidentifier(nm) && Meta.parse(s; raise=false) === nm && !all(==('_'), s)
    (is_name && !(nm in (:im, :I, :∑, :sum))) || throw(
        IncorrectArgument(
            "an operator cannot have the name \"$s\", which cannot be used as such in a formula";
            suggestion="choose another name",
            context=setter,
        ),
    )
    any(isnumeric, s) && throw(
        IncorrectArgument(
            "the name \"$s\" of an operator contains a digit";
            suggestion="the digits are the sites: `Z₁` is the operator `Z` on the site 1",
            context=setter,
        ),
    )
    return nothing
end

function _source(M::AbstractMatrix{<:Number}, setter)
    size(M, 1) == size(M, 2) || throw(
        IncorrectArgument(
            "the matrix of an operator is $(size(M, 1)) × $(size(M, 2))";
            suggestion="give a square matrix",
            context=setter,
        ),
    )
    return Matrix(M)    # not shared with the caller
end
function _source(
    Ms::Union{
        Tuple{AbstractMatrix,Vararg{AbstractMatrix}},AbstractVector{<:AbstractMatrix}
    },
    setter,
)
    k = length(Ms)
    return throw(
        IncorrectArgument(
            "1 name is given for $k matri$(k == 1 ? "x, in a collection" : "ces")";
            suggestion="give one matrix, or as many names as matrices",
            context=setter,
        ),
    )
end
function _source(f, setter)
    f isa Union{Number,AbstractArray,AbstractString,Symbol,Nothing,Tuple} && throw(
        IncorrectArgument(
            "the source of an operator is a $(typeof(f))";
            suggestion="give a matrix, or a function of the dimension of a site; for several names, also as many matrices",
            context=setter,
        ),
    )
    return f
end

function _operators!(pre::PreModel, names::Vector{Symbol}, sources, replace, setter)
    ops = operator_sources(pre)
    for nm in names
        _check_operator_name(nm, setter)
        haskey(ops, nm) &&
            !replace &&
            throw(
                PreconditionError(
                    "the operator $nm is already declared";
                    suggestion="call $setter with replace=true to replace it",
                    context=setter,
                ),
            )
    end
    check_new_names(pre, string.(names), :operators, setter)
    for (nm, f) in zip(names, sources)
        ops[nm] = f
    end
    pre.parts[:operators] = OperatorTable(ops)
    return nothing
end

"""
    operator!(pre, name, source; replace=false)
    operator!(pre, names, source; replace=false)

Give a name to an operator that can be placed on any site: `source` is a matrix, or a
function of the dimension of a site that returns a matrix, such as `ladder_matrix`. With
several names, `source` is a tuple or a vector of as many matrices, or a function that returns
them: `operator!(pre, (:X, :Y, :Z), spin_matrices)`. A name contains no digit. Requires
`quantum_state!`.
"""
function operator!(
    pre::PreModel, name::Union{Symbol,AbstractString}, source; replace::Bool=false
)
    setter = "operator!"
    _quantum_state(pre, setter)
    return _operators!(pre, [Symbol(name)], [_source(source, setter)], replace, setter)
end
function operator!(
    pre::PreModel, names::Union{Tuple,AbstractVector}, source; replace::Bool=false
)
    setter = "operator!"
    _quantum_state(pre, setter)
    isempty(names) && throw(
        IncorrectArgument(
            "no name is given"; suggestion="give at least one name", context=setter
        ),
    )
    nms = Symbol[Symbol(nm) for nm in names]
    k = length(nms)
    if source isa Union{Tuple,AbstractVector} && all(M -> M isa AbstractMatrix, source)
        length(source) == k || throw(
            IncorrectArgument(
                "$k name$(k == 1 ? " is" : "s are") given for $(length(source)) matrices";
                suggestion="give one matrix for each name",
                context=setter,
            ),
        )
        return _operators!(
            pre, nms, Any[_source(M, setter) for M in source], replace, setter
        )
    end
    f = _source(source, setter)
    f isa AbstractMatrix && throw(
        IncorrectArgument(
            "$(length(names)) names are given for one matrix";
            suggestion="with several names, give as many matrices, or a function of the dimension that returns them",
            context=setter,
        ),
    )
    ops = [Component(f, k, i) for i in 1:k]
    return _operators!(pre, nms, ops, replace, setter)
end

"""
$(TYPEDSIGNATURES)

Remove the name `name` of an operator. The terms of the Hamiltonian hold their matrices, and
do not change.
"""
function remove_operator!(pre::PreModel, name::Union{Symbol,AbstractString})
    nm = Symbol(name)
    ops = operator_sources(pre)
    haskey(ops, nm) || throw(
        PreconditionError(
            "no operator $nm";
            suggestion=if isempty(ops)
                "no operator is declared"
            else
                "known: " * join(keys(ops), ", ")
            end,
            context="remove_operator!",
        ),
    )
    delete!(ops, nm)
    isempty(ops) && delete!(pre.parts, :operators)
    return nothing
end

# Whether n is the product of the dimensions of some of the sites, at least one
function _fits(n::Int, dims::Vector{Int})
    products = Set{Int}()
    for d in dims
        n % d == 0 || continue
        union!(products, [x * d for x in products if (n ÷ x) % d == 0])
        push!(products, d)
    end
    return n in products
end

# ---------------------------------------------------------------------------------------
# Terms of the Hamiltonian
# ---------------------------------------------------------------------------------------

# The terms declared, a new vector; a dynamics of another form is discarded with `replace`.
_terms(::Nothing, replace, setter) = HamiltonianTerm[]
_terms(d::SchrodingerDynamics, replace, setter) = copy(d.terms)
function _terms(d::AbstractDynamics, replace, setter)
    replace || throw(
        PreconditionError(
            "dynamics of form $(nameof(typeof(d))) is already declared";
            suggestion="call with replace=true to discard it",
            context=setter,
        ),
    )
    return HamiltonianTerm[]
end

function _coefficient(a::Real, setter)
    isfinite(a) || throw(
        IncorrectArgument(
            "the coefficient is $a";
            got="$a",
            expected="a finite number",
            suggestion="give a finite coefficient",
            context=setter,
        ),
    )
    return float(a)
end
function _coefficient(@nospecialize(a), setter)
    a isa Number && throw(
        IncorrectArgument(
            "the coefficient $a is not real";
            suggestion="put the complex factor in the matrix, which must be Hermitian",
            context=setter,
        ),
    )
    a isa Union{AbstractArray,AbstractString,Symbol,Nothing,Tuple} && throw(
        IncorrectArgument(
            "the coefficient is a $(typeof(a))";
            suggestion="give a real number, or a function `a(t, u, v)`",
            context=setter,
        ),
    )
    return a
end

# a number uses nothing; `nothing` for a function stands for everything
_uses(::Real, ::Nothing, setter) = Set{Symbol}()
_uses(@nospecialize(a), ::Nothing, setter) = nothing
function _uses(@nospecialize(a), uses, setter)
    us = uses isa Symbol ? (uses,) : uses
    (us isa Union{Tuple,AbstractVector,AbstractSet} && all(u -> u isa Symbol, us)) || throw(
        IncorrectArgument(
            "uses must be a symbol or a collection of symbols, got $(repr(uses))";
            suggestion="use :time, :control, :variable, or the keys of extension arguments",
            context=setter,
        ),
    )
    a isa Real &&
        !isempty(us) &&
        throw(
            IncorrectArgument(
                "the coefficient is a number, and uses nothing";
                suggestion="remove uses, or give a function",
                context=setter,
            ),
        )
    return Set{Symbol}(us)
end

function _term_label(l, setter)
    s = Symbol(l)
    s === Symbol("") && throw(
        IncorrectArgument(
            "empty label"; suggestion="give a nonempty label", context=setter
        ),
    )
    return s
end

# the smallest k ≥ k0 such that `term_k` is free
function _default_index(labels::Set{Symbol}, k0::Int)
    k = k0
    while Symbol("term_", k) in labels
        k += 1
    end
    return k
end

# The position of the term `label`, or a vector, those of the terms that a local operator
# declared with this label, or `nothing`.
function _positions(terms, label)
    k = findfirst(t -> t.label === label, terms)
    isnothing(k) || return k
    ks = findall(t -> t.group === label, terms)
    return isempty(ks) ? nothing : ks
end
_label_list(terms) = join((":$(t.label)" for t in terms), ", ")

# Adds the parts `sites => matrix`, with the labels given by `label`, or puts them in place of
# the terms that `label` gave. Nothing is changed before the last line.
# Not compiled again for each function `a`, nor are the two methods that call it.
function _add_terms!(pre, parts, @nospecialize(a), uses, label, replace, setter)
    terms = _terms(pre.dynamics, replace, setter)
    _check_replace(terms, label, replace, setter)
    f, text = a isa WrittenCoefficient ? (a.coefficient, a.text) : (a, nothing)
    c = _coefficient(f, setter)
    us = _uses(c, uses, setter)
    l = isnothing(label) ? nothing : _term_label(label, setter)
    old = replace ? findall(t -> t.label === l || t.group === l, terms) : Int[]
    # a term of a group replaced by one term stays in the group
    own = isnothing(l) ? nothing : findfirst(i -> terms[i].label === l, old)
    group = isnothing(own) || length(parts) > 1 ? l : terms[old[own]].group
    first_index = isempty(old) ? length(terms) + 1 : first(old)
    deleteat!(terms, old)
    # the label of a group also names its terms: no other term takes it
    isnothing(l) || _check_free(terms, l, setter)
    labels = Set{Symbol}(t.label for t in terms)
    union!(labels, (t.group for t in terms))
    new = HamiltonianTerm[]
    k = 0
    for (i, (s, M)) in enumerate(parts)
        li = if isnothing(l)
            k = _default_index(labels, k + 1)
            Symbol("term_", k)
        else
            length(parts) == 1 ? l : Symbol(l, "_", i)
        end
        li === l || _check_free(terms, li, setter)
        push!(labels, li)
        u = isnothing(us) ? nothing : copy(us)
        push!(new, HamiltonianTerm(s, M, c, u, li, something(group, li), text))
    end
    splice!(terms, first_index:(first_index - 1), new)
    pre.dynamics = SchrodingerDynamics(terms)
    return nothing
end

# throws when `label` is that of a term or of a group
function _check_free(terms, label, setter)
    ks = _positions(terms, label)
    isnothing(ks) && return nothing
    return throw(
        PreconditionError(
            if ks isa Int
                "a term labelled :$label is already declared"
            else
                "the label :$label is that of the terms $(_label_list(terms[ks]))"
            end;
            suggestion="choose another label, or call with replace=true to replace it",
            context=setter,
        ),
    )
end

function _check_replace(terms, label, replace, setter)
    replace &&
        isnothing(label) &&
        !isempty(terms) &&
        throw(
            IncorrectArgument(
                "replace=true is given without a label";
                suggestion="give the label of the term to replace",
                context=setter,
            ),
        )
    return nothing
end

"""
    hamiltonian_term!(pre, sites, matrix, a; uses, label, replace=false)
    hamiltonian_term!(pre, P, a; uses, label, replace=false)

Add the term ``a(t, u, v)\\,P`` to the Hamiltonian ``H`` of the Schrödinger equation
``q'(t) = -i\\,H\\,q(t)``. Requires `quantum_state!`.

1. `sites` is an integer, or distinct integers in any order, and `matrix` a Hermitian matrix in
   the order `kron(site, site, …)`. The term is stored with its sites sorted.
2. `a` is a real number, or a function `a(t, u, v)` with a real value.
3. `uses` says what the function depends on: a symbol or a collection of symbols among
   `:time`, `:control`, `:variable` and the keys of the extension arguments, or `()`. By
   default, all the arguments of the problem, the time only if the problem is not autonomous.
   This is always right; `uses` makes the description more precise, for `is_drift` and
   `is_constant`. It must not omit an argument: `TestKit.check_conventions` looks for one.
4. `label` is unique among the terms, by default `:term_k`. With `replace=true`, the new term
   takes the place of the one with this label, or of those that this label gave. No other term
   can take a label that gave several terms. A term `:l_1` replaced by one term is still one of
   those of `:l`; replaced by several, it is not.

With a local operator `P`, there is one term for each set of sites, all with the coefficient
`a`. With several terms, the label `l` gives `l_1`, `l_2`, …, and `l` stands for all of them in
`hamiltonian_term`, `update_hamiltonian_term!` and `remove_hamiltonian_term!`. A multiple of the
identity is added to the first of the other parts; alone, it is an error, since it only changes
the global phase.
"""
function hamiltonian_term!(
    pre::PreModel,
    sites,
    matrix,
    @nospecialize(a);
    uses=nothing,
    label::Union{Nothing,Symbol,AbstractString}=nothing,
    replace::Bool=false,
)
    setter = "hamiltonian_term!"
    q = _quantum_state(pre, setter)
    s = _term_sites(sites, q.dims, setter)
    S = sort(s)
    M = _embed(_term_matrix(matrix, s, q.dims, setter), s, S, q.dims)
    return _add_terms!(pre, [S => M], a, uses, label, replace, setter)
end

function _term_sites(sites, dims, setter)
    ok =
        sites isa Integer ||
        (sites isa Union{Tuple,AbstractVector} && all(s -> s isa Integer, sites))
    (ok && !isempty(sites)) || throw(
        IncorrectArgument(
            "sites must be an integer or a collection of integers, got $(repr(sites))";
            suggestion="write 1, or (1, 2)",
            context=setter,
        ),
    )
    s = _sites(sites)
    _check_sites(s, dims, setter)
    return s
end

function _term_matrix(M, sites, dims, setter)
    M isa AbstractMatrix{<:Number} || throw(
        IncorrectArgument(
            "the matrix of a term must be a matrix of numbers, got a $(typeof(M))";
            got="a $(typeof(M))",
            suggestion="give a matrix of numbers",
            context=setter,
        ),
    )
    _check_size(M, sites, dims, setter)
    return hermitian(M, sites, setter)
end

function hamiltonian_term!(
    pre::PreModel,
    P::LocalOperator,
    @nospecialize(a);
    uses=nothing,
    label::Union{Nothing,Symbol,AbstractString}=nothing,
    replace::Bool=false,
)
    setter = "hamiltonian_term!"
    q = _quantum_state(pre, setter)
    P.dims == q.dims || throw(
        IncorrectArgument(
            "the operator acts on sites of dimensions $(_list(P.dims)), and the problem has sites of dimensions $(_list(q.dims))";
            got=_list(P.dims),
            expected=_list(q.dims),
            suggestion="give an operator on the sites of the problem",
            context=setter,
        ),
    )
    return _add_terms!(pre, _term_parts(P, setter), a, uses, label, replace, setter)
end

function _term_parts(P::LocalOperator, setter)
    parts, scale = merged_parts(P, setter)
    return [s => hermitian(M, s, setter; scale) for (s, M) in parts]
end

"""
$(TYPEDSIGNATURES)

The parts of a local operator that make the terms of a Hamiltonian, and the largest norm of the
parts of `P`: those that are zero to rounding are dropped, and a multiple of the identity is
added to the first other part.
"""
function merged_parts(P::LocalOperator, setter)
    # zero to rounding: what remains of parts that cancel each other
    scale = maximum(norm ∘ last, operator_parts(P); init=0.0)
    tol = 10 * eps(real(eltype(last(first(P.parts))))) * scale
    parts = filter(p -> norm(last(p)) > tol, operator_parts(P))
    isempty(parts) && throw(
        IncorrectArgument(
            "the operator is zero"; suggestion="give a nonzero operator", context=setter
        ),
    )
    k = findfirst(p -> isempty(first(p)), parts)
    if !isnothing(k)
        z = only(last(parts[k]))
        deleteat!(parts, k)
        isempty(parts) && throw(
            IncorrectArgument(
                "the operator is a multiple of the identity";
                suggestion="remove it: it only changes the global phase",
                context=setter,
            ),
        )
        s, M = parts[1]
        parts[1] = s => M + z * one(M)
    end
    return parts, scale
end

# the position of a term, or those of a group: see `_positions`
function _find_terms(d, label, context)
    terms = d isa SchrodingerDynamics ? d.terms : HamiltonianTerm[]
    ks = _positions(terms, label)
    isnothing(ks) || return ks
    return throw(
        PreconditionError(
            "no term labelled :$label";
            suggestion=if isempty(terms)
                "the Hamiltonian has no term"
            else
                labels = unique!([[t.label for t in terms]; [t.group for t in terms]])
                "known labels: " * join((":$l" for l in labels), ", ")
            end,
            context,
        ),
    )
end

"""
    update_hamiltonian_term!(pre, label; matrix, sites, coefficient, uses)

Change the matrix, the coefficient or what it uses, in the term `label`. The term keeps its
sites: `sites` gives them in the order of the new matrix, `kron(site, site, …)`, as in
`hamiltonian_term!`. It is required with a new matrix for a term on several sites, which are
stored sorted: `update_hamiltonian_term!(pre, :zx; sites=(2, 1), matrix=kron(Z, X))`. A new
coefficient without `uses` is taken to use everything when it is a function, as in
`hamiltonian_term!`.

The label given with a local operator stands for all the terms it gave: their coefficient or
what it uses changes, and a new matrix is an error, since each has its own.
"""
function update_hamiltonian_term!(
    pre::PreModel,
    label::Union{Symbol,AbstractString};
    matrix=nothing,
    sites=nothing,
    coefficient=nothing,
    uses=nothing,
)
    setter = "update_hamiltonian_term!"
    ks = _find_terms(pre.dynamics, Symbol(label), setter)
    q = _quantum_state(pre, setter)
    terms = copy((pre.dynamics::SchrodingerDynamics).terms)
    length(ks) > 1 &&
        !(isnothing(matrix) && isnothing(sites)) &&
        throw(
            IncorrectArgument(
                "the label :$label is that of $(length(ks)) terms, $(_label_list(terms[ks])), and a matrix is that of one term";
                suggestion="update the terms one by one, or declare the operator again with hamiltonian_term!(...; label=:$label, replace=true)",
                context=setter,
            ),
        )
    # the new terms first: nothing is changed when one is an error
    new = [_updated_term(terms[k], q, matrix, sites, coefficient, uses, setter) for k in ks]
    for (k, t) in zip(ks, new)
        terms[k] = t
    end
    pre.dynamics = SchrodingerDynamics(terms)
    return nothing
end

function _updated_term(t, q, matrix, sites, @nospecialize(coefficient), uses, setter)
    M = t.matrix
    if !isnothing(matrix)
        _check_sites(t.sites, q.dims, setter)       # they can have changed
        s = _matrix_sites(sites, t, q.dims, setter)
        M = _embed(_term_matrix(matrix, s, q.dims, setter), s, t.sites, q.dims)
    elseif !isnothing(sites)
        throw(
            IncorrectArgument(
                "sites is given without a matrix";
                suggestion="sites is the order in which a new matrix is given; to change the sites of a term, declare it again with hamiltonian_term!(...; label=:$(t.label), replace=true)",
                context=setter,
            ),
        )
    end
    c = isnothing(coefficient) ? t.coefficient : _coefficient(coefficient, setter)
    us = isnothing(coefficient) && isnothing(uses) ? t.uses : _uses(c, uses, setter)
    text = isnothing(coefficient) ? t.text : nothing
    return HamiltonianTerm(t.sites, M, c, us, t.label, t.group, text)
end

# the sites of the term, in the order of its new matrix
function _matrix_sites(sites, t, dims, setter)
    if isnothing(sites)
        length(t.sites) == 1 && return t.sites
        throw(
            IncorrectArgument(
                "the term :$(t.label) acts on the sites $(_list(t.sites)), and the order of the new matrix is not given";
                suggestion="give it with sites, for example sites=($(_list(t.sites))) for a matrix kron(site $(t.sites[1]), site $(t.sites[2]), …)",
                context=setter,
            ),
        )
    end
    s = _term_sites(sites, dims, setter)
    sort(s) == t.sites || throw(
        IncorrectArgument(
            "the term :$(t.label) acts on the sites $(_list(t.sites)), not $(_list(s))";
            got=_list(s),
            expected="$(_list(t.sites)), in any order",
            suggestion="to change the sites of a term, declare it again with hamiltonian_term!(...; label=:$(t.label), replace=true)",
            context=setter,
        ),
    )
    return s
end

"""
$(TYPEDSIGNATURES)

Remove the term `label` of the Hamiltonian, or all the terms that a local operator declared
with this label.
"""
function remove_hamiltonian_term!(pre::PreModel, label::Union{Symbol,AbstractString})
    ks = _find_terms(pre.dynamics, Symbol(label), "remove_hamiltonian_term!")
    terms = deleteat!(copy((pre.dynamics::SchrodingerDynamics).terms), ks)
    pre.dynamics = isempty(terms) ? nothing : SchrodingerDynamics(terms)
    return nothing
end

# ---------------------------------------------------------------------------------------
# Validation
# ---------------------------------------------------------------------------------------

"""
$(TYPEDSIGNATURES)

Inconsistencies between a quantum state, the dynamics and the initial value. `autonomous` says
whether the problem is.
"""
function Models.state_issues(
    @nospecialize(a::QuantumState), pre::PreModel, autonomous::Bool
)
    d = pre.dynamics
    issues = isnothing(declared_initial_state(pre)) ? initial_issues(nothing, a) : Issue[]
    isnothing(d) && return issues
    d isa SchrodingerDynamics && return append!(
        issues, terms_issues(d, a.dims, coefficient_arguments(pre), autonomous)
    )
    return push!(
        issues,
        Issue(
            "the state is a quantum one, and the dynamics is given by dynamics! ($(nameof(typeof(d))))";
            suggestion="write the Hamiltonian with hamiltonian_term!(...; replace=true)",
            context="dynamics",
        ),
    )
end

Models.dynamics_setter(::QuantumState) = "hamiltonian_term!"
PreModels.cost_suggestion(::QuantumState) = "give mayer, lagrange, or both, or input"

"The arguments of the coefficients, except the time: control, variable, extension arguments."
function coefficient_arguments(pre::PreModel)
    out = Set{Symbol}(keys(pre.extensions))
    isnothing(pre.control) || push!(out, :control)
    isnothing(pre.variable) || push!(out, :variable)
    return out
end

function PreModels.part_issues(t::OperatorTable, ::StateArgument)
    return [
        Issue(
            "operators are declared ($(join(keys(t.sources), ", "))), and the state is real";
            suggestion="remove them with remove_operator!, or declare the state with quantum_state!(...; replace=true)",
            context="operators",
        ),
    ]
end
function PreModels.part_issues(t::OperatorTable, @nospecialize(a::QuantumState))
    issues = Issue[]
    for (nm, M) in t.sources
        (M isa AbstractMatrix && !_fits(size(M, 1), a.dims)) || continue
        n = size(M, 1)
        push!(
            issues,
            Issue(
                "the operator $nm is $n × $n, and fits no set of sites, of dimensions $(_list(a.dims))";
                suggestion="declare it again with operator!(...; replace=true), or remove it with remove_operator!",
                context="operators",
            ),
        )
    end
    return issues
end
function PreModels.part_issues(::FixedInitialState, ::StateArgument)
    return [
        Issue(
            "an initial state is declared with initial_state!, and the state is real";
            suggestion="remove it with remove_initial_state!, or declare the state with quantum_state!(...; replace=true)",
            context="initial state",
        ),
    ]
end
PreModels.part_issues(E::FixedInitialState, a::QuantumState) = initial_issues(E, a)

end # module
