"""
Quantum problems: the state on a product of sites, its initial value, and the Schrödinger
equation, whose Hamiltonian is a sum of local terms.
"""
module Schrodinger

using DocStringExtensions: TYPEDEF, TYPEDFIELDS, TYPEDSIGNATURES
using LinearAlgebra: UniformScaling, I, norm
using ..Basics
using ..Basics: Basics, dimension, components, map_functions
using ..Arguments
using ..Arguments: Arguments, argument_names, implicit_names, is_complex, is_time_dependent
using ..Dynamics
using ..Dynamics: Dynamics, dynamics_issues
using ..PreModels
using ..PreModels: PreModels, check_dynamics
using ..PreModels: AbstractPart
using ..Constraints: Constraints, box_refusal
using ..Operators: _list, _dimension

export QuantumState, state_size, component_index, FixedInitialState, initial_value
export HamiltonianTerm, SchrodingerDynamics, is_drift, is_constant

# ---------------------------------------------------------------------------------------
# State
# ---------------------------------------------------------------------------------------

"""
$(TYPEDEF)

The state of a quantum problem, on sites of dimensions `dims`: a complex array, with one row
for each vector of the basis. The shape `S` is `:propagator` (a square matrix), `:state` (a
vector) or `:states` (a matrix with `columns` columns). The entries of a vector have names,
by default `q₁`, …, `qₙ`; these are not stored, since there can be many of them. The size of
the array, `N`, is in the type, computed by the constructor
`QuantumState{S}(name, dims, columns, entries)`.

$(TYPEDFIELDS)
"""
struct QuantumState{S,N} <: AbstractArgument
    "name of the state"
    name::String
    "dimensions of the sites"
    dims::Vector{Int}
    "number of columns (1 for a vector)"
    columns::Int
    "names of the entries of a vector, or `nothing` for the default ones"
    entries::Union{Nothing,Vector{String}}
    function QuantumState{S}(name, dims, columns, entries) where {S}
        n = prod(dims)
        N = S === :state ? (n,) : (n, Int(columns))
        return new{S,N}(name, dims, columns, entries)
    end
end

Basics.dimension(::QuantumState{S,N}) where {S,N} = N[1]
Arguments.is_time_dependent(::QuantumState) = true
Arguments.is_complex(::QuantumState) = true

_entry(a::QuantumState, i::Integer) = string(a.name, Arguments.subscript(i))
Basics.components(::QuantumState) = String[]
function Basics.components(a::QuantumState{:state})
    e = a.entries
    return isnothing(e) ? String[_entry(a, i) for i in 1:dimension(a)] : copy(e)
end

# the default names of the entries are recognised by `component_index`, not listed
Arguments.argument_names(a::QuantumState) = String[a.name; something(a.entries, String[])]

"""
$(TYPEDSIGNATURES)

The index of the entry named `nm` of the state, or `nothing`.
"""
component_index(::QuantumState, nm::AbstractString) = nothing
function component_index(a::QuantumState{:state}, nm::AbstractString)
    e = a.entries
    isnothing(e) || return findfirst(==(nm), e)
    startswith(nm, a.name) || return nothing
    digits = collect(chopprefix(nm, a.name))
    (isempty(digits) || length(digits) > 18) && return nothing
    k = 0
    for c in digits
        d = findfirst(==(c), Arguments.SUBSCRIPTS)
        isnothing(d) && return nothing
        k = 10k + d - 1
    end
    # `q₀₁` is not a name
    return 1 ≤ k ≤ dimension(a) && first(digits) != '₀' ? k : nothing
end

"""
$(TYPEDSIGNATURES)

The size of the state, as an array: `(n,)` for a vector, `(n, k)` for a matrix.
"""
state_size(::QuantumState{S,N}) where {S,N} = N
# always an array, also in dimension 1
Basics.value_size(a::QuantumState) = state_size(a)

# the default names of the entries are not listed
function Arguments.implicit_names(a::QuantumState, names)
    isnothing(a.entries) || return String[]     # already in the names
    return String[nm for nm in names if !isnothing(component_index(a, nm))]
end

function Constraints.box_refusal(::QuantumState)
    return (
        "an entry of a quantum state is complex, and has no order",
        "bound `abs2` of this entry, with a constraint of kind :path",
    )
end

function Base.:(==)(a::QuantumState{S}, b::QuantumState{R}) where {S,R}
    return S === R &&
           a.name == b.name &&
           a.dims == b.dims &&
           a.columns == b.columns &&
           a.entries == b.entries
end
function Base.hash(a::QuantumState{S}, h::UInt) where {S}
    return hash(
        a.entries, hash(a.columns, hash(a.dims, hash(a.name, hash((:QuantumState, S), h))))
    )
end

# ---------------------------------------------------------------------------------------
# Initial value
# ---------------------------------------------------------------------------------------

"""
$(TYPEDEF)

A known initial value of the state: an array, or `I` for the identity, which is then formed
only when it is read.

$(TYPEDFIELDS)
"""
struct FixedInitialState{V<:Union{UniformScaling{Bool},Array{<:Complex}}} <: AbstractPart
    "the value"
    value::V
end

# `isequal`, consistent with `hash`; the models compare `I` and the matrix of the identity as equal
function Base.:(==)(a::FixedInitialState, b::FixedInitialState)
    return (a.value isa Array) == (b.value isa Array) && isequal(a.value, b.value)
end
Base.hash(a::FixedInitialState, h::UInt) = hash(a.value, hash(:FixedInitialState, h))
Base.copy(a::FixedInitialState) = FixedInitialState(_copy(a.value))
_copy(E::UniformScaling) = E
_copy(E::Array) = copy(E)

"""
$(TYPEDSIGNATURES)

The initial value as an array with the size of the state `a`, not shared. `nothing` stands for
the default, the identity.
"""
initial_value(E::FixedInitialState, a::QuantumState) = _value(E.value, a)
initial_value(::Nothing, a::QuantumState) = _value(I, a)
_value(E::Array, a) = copy(E)
_value(E::UniformScaling, a) = Matrix{ComplexF64}(E, dimension(a), a.columns)

_size_text(::Tuple{}) = "a number"
_size_text(s::Tuple{Int}) = "a vector of length $(s[1])"
_size_text(s::Tuple) = "a matrix of size " * join(s, " × ")

"""
$(TYPEDSIGNATURES)

The matrix of the identity given as a target, `J`, for the state `a`, whose matrix is square.
"""
function identity_target(J::UniformScaling, a, context)
    square = a isa QuantumState && a.columns == dimension(a) && length(state_size(a)) == 2
    (isone(J.λ) && square) || throw(
        IncorrectArgument(
            if square
                "the target is $(J.λ) times the identity"
            else
                "the target is the identity, and the state is not a square matrix"
            end;
            suggestion="give an array with the size of the state",
            context,
        ),
    )
    return Matrix{ComplexF64}(I, dimension(a), dimension(a))
end

"""
$(TYPEDSIGNATURES)

Throws an error when the target `E` cannot be reached because of its norm: the columns of the
state have norm 1, and some of their entries a norm at most 1. `whole` says whether `E` has all the
rows.
"""
function check_reachable(E::Array{Complex{T}}, whole::Bool, context) where {T}
    whole && return check_norms(E, "the target", context)
    for q in eachcol(E)
        r = norm(q)
        r ≤ 1 + 100 * sqrt(T(length(q))) * eps(T) || throw(
            IncorrectArgument(
                "the target has norm $r on $(length(q)) entr$(length(q) == 1 ? "y" : "ies") of the state";
                suggestion="the norm of a column of the state is 1, hence at most 1 on some entries",
                context,
            ),
        )
    end
    return nothing
end

"Throws an error when a column of `E`, named `what` in the message, has not norm 1 to rounding."
function check_norms(E::Array{Complex{T}}, what::String, context) where {T}
    for (c, q) in enumerate(eachcol(E))
        r = norm(q)
        abs(r - 1) ≤ 100 * sqrt(T(length(q))) * eps(T) || throw(
            IncorrectArgument(
                E isa Vector ? "$what has norm $r" : "column $c of $what has norm $r";
                suggestion="divide it by its norm",
                context,
            ),
        )
    end
    return nothing
end

"""
$(TYPEDSIGNATURES)

Inconsistencies of the initial value (`nothing` when it is not declared) with the state.
"""
function initial_issues(E::FixedInitialState, a::QuantumState{S}) where {S}
    V = E.value
    ok = V isa UniformScaling ? S === :propagator : size(V) == state_size(a)
    ok && return Issue[]
    what = V isa UniformScaling ? "the identity" : _size_text(size(V))
    return [
        Issue(
            "the initial state is $what, and the state is $(_size_text(state_size(a)))";
            suggestion="give it again with initial_state!(pre, E; replace=true)",
            context="initial state",
        ),
    ]
end
initial_issues(::Nothing, ::QuantumState{:propagator}) = Issue[]
function initial_issues(::Nothing, ::QuantumState)
    return [
        Issue(
            "the initial state is not declared";
            suggestion="call initial_state!",
            context="initial state",
        ),
    ]
end

# ---------------------------------------------------------------------------------------
# Terms of the Hamiltonian
# ---------------------------------------------------------------------------------------

"""
$(TYPEDEF)

What is written in a statement for the coefficient of a term, for the display and the messages.

$(TYPEDFIELDS)
"""
struct CoefficientText
    "the product, with the values of the indices of the sums"
    product::Symbol
    "each factor that is a function"
    factors::Vector{Symbol}
end
Base.:(==)(a::CoefficientText, b::CoefficientText) = a.product === b.product
Base.hash(a::CoefficientText, h::UInt) = hash(a.product, hash(:CoefficientText, h))

# A coefficient with its text, on its way to the term, where they are separate: a text in the
# coefficient would prevent its use on a GPU.
struct WrittenCoefficient
    coefficient::Any
    text::CoefficientText
end

"""
$(TYPEDEF)

A term ``a(t, u, v)\\,P`` of a Hamiltonian, where ``P`` is the Hermitian matrix `matrix` on
`sites`, tensored with the identity on the other sites. See `hamiltonian_term!`,
`is_drift`, `is_constant`.

To evaluate the coefficients of a model, use `hamiltonian_coefficients(qu)`: the type of the field
`coefficient` is not known to the compiler.

$(TYPEDFIELDS)
"""
struct HamiltonianTerm{T<:AbstractFloat}
    "sites, sorted"
    sites::Vector{Int}
    "Hermitian matrix, in the order `kron(site, site, …)`"
    matrix::Matrix{Complex{T}}
    "a real number, or a function `a(t, u, v)`"
    coefficient::Any
    "what the coefficient depends on: `:time`, `:control`, `:variable`, keys of extension
    arguments; `nothing` in a pre-model when it is not given, for everything"
    uses::Union{Nothing,Set{Symbol}}
    "label"
    label::Symbol
    "internal: the label given with a local operator, common to its terms; otherwise `label`"
    group::Symbol
    "internal: the coefficient as written in a statement, or `nothing`"
    text::Union{Nothing,CoefficientText}
end
function HamiltonianTerm(
    sites, matrix::Matrix{Complex{T}}, coefficient, uses, label, group, text=nothing
) where {T}
    return HamiltonianTerm{T}(sites, matrix, coefficient, uses, label, group, text)
end

"""
$(TYPEDSIGNATURES)

Whether the coefficient of the term does not use the control. It can use the time.
"""
is_drift(term::HamiltonianTerm) = _without(term.uses, :control)

"""
$(TYPEDSIGNATURES)

Whether the coefficient of the term uses neither the control nor the time.
"""
function is_constant(term::HamiltonianTerm)
    return _without(term.uses, :control) && _without(term.uses, :time)
end

_without(::Nothing, what) = false       # not given: everything
_without(uses::Set{Symbol}, what) = !(what in uses)

# the same term, with another coefficient; nothing mutable is shared
function _with(t::HamiltonianTerm, coefficient)
    uses = isnothing(t.uses) ? nothing : copy(t.uses)
    text = coefficient === t.coefficient ? t.text : nothing
    return HamiltonianTerm(
        copy(t.sites), copy(t.matrix), coefficient, uses, t.label, t.group, text
    )
end

Base.copy(t::HamiltonianTerm) = _with(t, t.coefficient)
# consistent with `hash`; the group only says how the term was declared
function Base.:(==)(a::HamiltonianTerm, b::HamiltonianTerm)
    return a.label === b.label &&
           a.sites == b.sites &&
           isequal(a.matrix, b.matrix) &&
           isequal(a.coefficient, b.coefficient) &&
           a.text == b.text &&
           a.uses == b.uses
end
function Base.hash(t::HamiltonianTerm, h::UInt)
    h = hash(t.text, hash(t.label, hash(:HamiltonianTerm, h)))
    return hash(t.uses, hash(t.coefficient, hash(t.matrix, hash(t.sites, h))))
end

"""
$(TYPEDSIGNATURES)

The matrix `M` as the matrix of a term: Hermitian to rounding,
``\\lVert M - M^*\\rVert \\le 100\\,\\varepsilon\\,\\lVert M\\rVert``, and stored as
``(M + M^*)/2``. `sites` is for the message; `scale` is the norm on the right-hand side, that
of the whole operator when the matrix is a part of it.
"""
function hermitian(M::AbstractMatrix{<:Number}, sites, context; scale=norm(M))
    what = "the matrix on $(_sites_text(sites))"
    fix = "a term is a real coefficient times a Hermitian matrix: add the adjoint, as in `a + a'`"
    return hermitian(M, what, fix, context; scale)
end
function hermitian(
    M::AbstractMatrix{<:Number}, what::String, suggestion::String, context; scale=norm(M)
)
    T = float(real(eltype(M)))
    A = Matrix{Complex{T}}(M)
    all(isfinite, A) || throw(
        IncorrectArgument(
            "$what has an entry that is not finite";
            suggestion="give finite entries",
            context,
        ),
    )
    norm(A - A') ≤ 100 * eps(T) * scale ||
        throw(IncorrectArgument("$what is not Hermitian"; suggestion, context))
    return (A + A') / 2 .+ zero(Complex{T})      # no -0.0: equal matrices have the same hash
end
_sites_text(s) = length(s) == 1 ? "site $(only(s))" : "sites $(_list(s))"

"""
$(TYPEDEF)

The Schrödinger equation ``q'(t) = -i\\,H(t, u(t), v)\\,q(t)``, where the Hamiltonian ``H``
is the sum of the terms. It is written with `hamiltonian_term!`.

$(TYPEDFIELDS)
"""
struct SchrodingerDynamics <: AbstractDynamics
    "terms, in order of declaration"
    terms::Vector{HamiltonianTerm}
end

# with a real state
function Dynamics.dynamics_issues(::SchrodingerDynamics, n::Int)
    return [
        Issue(
            "the Hamiltonian has terms, and the state is real";
            suggestion="replace them with dynamics!(pre, f!; replace=true), or declare the state with quantum_state!(...; replace=true)",
            context="dynamics",
        ),
    ]
end

# With a quantum state, the dynamics is the Schrödinger equation.
function PreModels.check_dynamics(::QuantumState, d, setter::String)
    d isa SchrodingerDynamics && return nothing
    return throw(
        PreconditionError(
            "the state is a quantum one: its dynamics is the Schrödinger equation";
            suggestion="write the Hamiltonian with hamiltonian_term!",
            context=setter,
        ),
    )
end

function Base.copy(d::SchrodingerDynamics)
    return SchrodingerDynamics(HamiltonianTerm[copy(t) for t in d.terms])
end
Base.:(==)(a::SchrodingerDynamics, b::SchrodingerDynamics) = a.terms == b.terms
Base.hash(d::SchrodingerDynamics, h::UInt) = hash(d.terms, hash(:SchrodingerDynamics, h))

function Basics.map_functions(w, d::SchrodingerDynamics)
    return SchrodingerDynamics(
        HamiltonianTerm[
            t.coefficient isa Number ? copy(t) : _with(t, w(t.coefficient)) for t in d.terms
        ],
    )
end

"""
$(TYPEDSIGNATURES)

Inconsistencies of the terms with sites of dimensions `dims`, and with the arguments that a
coefficient can use, `arguments` (`:time` is one of them unless the problem is autonomous).
"""
function terms_issues(
    d::SchrodingerDynamics, dims::Vector{Int}, arguments, autonomous::Bool
)
    issues = Issue[]
    ctx = "hamiltonian"
    isempty(d.terms) && push!(
        issues,
        Issue(
            "the Hamiltonian has no term";
            suggestion="call hamiltonian_term!",
            context=ctx,
        ),
    )
    labels = [t.label for t in d.terms]
    allunique(labels) || push!(
        issues,
        Issue("two terms have the same label"; suggestion="labels are unique", context=ctx),
    )
    p = length(dims)
    for t in d.terms
        fix = "declare it again with hamiltonian_term!(...; label=:$(t.label), replace=true), or remove it; in a block, write the equation again, with `replace`"
        if isempty(t.sites) ||
            !allunique(t.sites) ||
            !issorted(t.sites) ||
            !all(s -> 1 ≤ s ≤ p, t.sites)
            push!(
                issues,
                Issue(
                    "the term :$(t.label) is on $(_sites_text(t.sites)), and the problem has $p sites";
                    suggestion=fix,
                    context=ctx,
                ),
            )
        else
            n = _dimension(dims, t.sites)
            size(t.matrix) == (n, n) || push!(
                issues,
                Issue(
                    "the matrix of the term :$(t.label) is $(size(t.matrix, 1)) × $(size(t.matrix, 2)), and $(_sites_text(t.sites)) of dimensions $(_list(dims[t.sites])) need $n × $n";
                    suggestion=fix,
                    context=ctx,
                ),
            )
        end
        for k in sort!(collect(something(t.uses, Symbol[])))
            reason = if k === :time
                if autonomous
                    "the time, and the problem is declared autonomous"
                else
                    nothing
                end
            elseif k in arguments
                nothing
            else
                ":$k, which is not an argument of the coefficients of this problem"
            end
            isnothing(reason) || push!(
                issues,
                Issue(
                    "the term :$(t.label) uses $reason";
                    suggestion=if k === :time
                        "call time_dependence!(pre; autonomous=false, replace=true), or update the term"
                    else
                        "update it with update_hamiltonian_term!(pre, :$(t.label); ...)"
                    end,
                    context=ctx,
                ),
            )
        end
    end
    return issues
end

"The terms of a model: what they use is resolved, and their matrices have one type."
function resolved_terms(d::SchrodingerDynamics, everything::Set{Symbol})
    T = mapreduce(t -> real(eltype(t.matrix)), promote_type, d.terms)
    return _resolved(T, d, everything)
end
function _resolved(::Type{T}, d, everything) where {T}
    return HamiltonianTerm{T}[
        HamiltonianTerm{T}(
            copy(t.sites),
            Matrix{Complex{T}}(t.matrix),
            t.coefficient,
            copy(something(t.uses, everything)),
            t.label,
            t.group,
            t.text,
        ) for t in d.terms
    ]
end

# ---------------------------------------------------------------------------------------
# Coefficients
# ---------------------------------------------------------------------------------------

"""
$(TYPEDEF)

The coefficients of a Hamiltonian as one function: `a!(a, t, u, v)` writes them into `a`, in
the order of the terms. It does not allocate. The coefficients of the same type (as the terms
of a sum over the sites) are stored together, so that the size of the compiled code does not
grow with the number of sites.

$(TYPEDFIELDS)
"""
struct Coefficients{G<:Tuple}
    "for each type, the coefficients and their indices"
    groups::G
end

struct Group{F}
    indices::Vector{Int}
    coefficients::Vector{F}
end

function Coefficients(terms::Vector{<:HamiltonianTerm})
    indices = Vector{Int}[]
    types = Any[]
    for (k, t) in enumerate(terms)
        F = typeof(t.coefficient)
        i = findfirst(x -> x === F, types)
        isnothing(i) ? (push!(types, F); push!(indices, [k])) : push!(indices[i], k)
    end
    groups = Any[_group(F, ks, terms) for (F, ks) in zip(types, indices)]
    return Coefficients(Tuple(groups))
end

# not compiled again for each function
function _group(@nospecialize(F), ks::Vector{Int}, terms)
    fs = Array{F,1}(undef, length(ks))
    for (i, k) in enumerate(ks)
        _set!(fs, i, terms[k].coefficient)
    end
    return Group{F}(ks, fs)
end
_set!(@nospecialize(fs), i::Int, @nospecialize(f)) = (Base.setindex!(fs, f, i); nothing)

@inline _coefficient(a::Real, args::Vararg{Any,K}) where {K} = a
@inline _coefficient(a::F, args::Vararg{Any,K}) where {F,K} = _real(a(args...), a)
@inline _real(x::Real, a) = x
@noinline function _real(x, @nospecialize(a))
    return throw(
        IncorrectArgument(
            "the coefficient$(coefficient_text(a)) of a term is a $(typeof(x)), not a real number";
            suggestion=if x isa Number
                "put the complex factors in the matrix, which must be Hermitian"
            else
                "return a number; a control or a variable of dimension 1 is a number"
            end,
            context="hamiltonian",
        ),
    )
end

"The formula of a coefficient, for a message, when it is known."
coefficient_text(a) = ""

# unrolled, as `Stacked`
@generated function (c::Coefficients{G})(a, args::Vararg{Any,K}) where {G,K}
    calls = [:(_write!(a, c.groups[$k], args...)) for k in 1:fieldcount(G)]
    return quote
        _check_length(a, c)
        $(calls...)
        return nothing
    end
end
@inline function _check_length(a, c::Coefficients)
    n = sum(g -> length(g.indices), c.groups; init=0)
    return length(a) ≥ n ? nothing : _too_short(length(a), n)
end
# The errors of the functions that a kernel may call are lazy, and not those of CTBase, which hold
# strings: building a string would keep the function from being compiled for a GPU.
@noinline function _too_short(m, n)
    return throw(
        DimensionMismatch(
            LazyString(
                "hamiltonian_coefficients: the vector of the coefficients has length ",
                m,
                ", and the Hamiltonian has ",
                n,
                " terms",
            ),
        ),
    )
end
function _write!(a, g::Group, args::Vararg{Any,K}) where {K}
    for (k, f) in zip(g.indices, g.coefficients)
        a[k] = _coefficient(f, args...)
    end
    return nothing
end

"The type of the coefficients that are numbers, `Bool` without any."
@generated function constant_type(::Coefficients{G}) where {G}
    Fs = [fieldtype(fieldtype(G, k), :coefficients) for k in 1:fieldcount(G)]
    return promote_type(Bool, (eltype(F) for F in Fs if eltype(F) <: Real)...)
end

# ---------------------------------------------------------------------------------------
# Application of the Hamiltonian
# ---------------------------------------------------------------------------------------

# A local matrix with what is needed to apply it. A row i of the state (from 0) is on the
# level (i ÷ strides[a]) % dims[a] of the site number a of the term.
struct LocalMatrix{T}
    transposed::Matrix{Complex{T}}
    dims::Vector{Int}
    strides::Vector{Int}
    offsets::Vector{Int}        # of the levels of the term, in the rows of the state
end

LocalMatrix(t::HamiltonianTerm, dims::Vector{Int}) = LocalMatrix(t.matrix, t.sites, dims)
function LocalMatrix(M::Matrix{Complex{T}}, sites::Vector{Int}, dims::Vector{Int}) where {T}
    strides = Int[prod(@view dims[(s + 1):end]; init=1) for s in sites]
    ds = dims[sites]
    offsets = [0]
    for (d, r) in zip(ds, strides)      # the first site is the slowest index
        offsets = [o + l * r for o in offsets for l in 0:(d - 1)]
    end
    return LocalMatrix{T}(permutedims(M), ds, strides, offsets)
end

# the row i of the product of M, tensored with the identity, and of the column c of q
@inline function row_product(M::LocalMatrix, q, i::Int, c::Int)
    r = 0
    for (d, s) in zip(M.dims, M.strides)
        r = r * d + ((i - 1) ÷ s) % d
    end
    base = i - M.offsets[r + 1]
    z = zero(eltype(M.transposed)) * zero(eltype(q))
    for j in eachindex(M.offsets)
        z += M.transposed[j, r + 1] * q[base + M.offsets[j], c]
    end
    return z
end

# dq .+= -im * a * M * q
function _apply!(dq, a, M::LocalMatrix, q)
    for c in axes(q, 2), i in axes(q, 1)
        w = a * row_product(M, q, i, c)
        dq[i, c] += Complex(imag(w), -real(w))
    end
    return nothing
end

"""
$(TYPEDEF)

The right-hand side of the Schrödinger equation, `f!(dq, t, q, u, v)`, which writes
``-i\\,H(t, u, v)\\,q`` into `dq`. The terms are applied one after the other, without
allocation; the matrix of ``H`` is not formed. It is a reference, not made for speed.

$(TYPEDFIELDS)
"""
struct SchrodingerFunction{C<:Coefficients,T}
    "coefficients"
    coefficients::C
    "matrices, in the order of the terms"
    matrices::Vector{LocalMatrix{T}}
    "dimension of the space"
    n::Int
end

function SchrodingerFunction(terms::Vector{<:HamiltonianTerm}, a::QuantumState)
    ms = [LocalMatrix(t, a.dims) for t in terms]
    return SchrodingerFunction(Coefficients(terms), ms, dimension(a))
end

@generated function (f::SchrodingerFunction{Coefficients{G}})(
    dq, t, q, args::Vararg{Any,K}
) where {G,K}
    calls = [
        :(_apply!(dq, f.coefficients.groups[$k], f.matrices, t, q, args...)) for
        k in 1:fieldcount(G)
    ]
    return quote
        _check_sizes(dq, q, f.n)
        fill!(dq, zero(eltype(dq)))
        $(calls...)
        return nothing
    end
end
function _apply!(dq, g::Group, matrices::Vector, t, q, args::Vararg{Any,K}) where {K}
    for (k, f) in zip(g.indices, g.coefficients)
        _apply!(dq, _coefficient(f, t, args...), matrices[k], q)
    end
    return nothing
end

@inline function _check_sizes(dq, q, n)
    (size(q, 1) == n && size(dq) == size(q)) || _wrong_sizes(size(dq), size(q), n)
    return nothing
end
@noinline function _wrong_sizes(sdq, sq, n)
    return throw(
        DimensionMismatch(
            LazyString(
                "dynamics: the state has size ",
                sq,
                " and its derivative ",
                sdq,
                ", for a space of dimension ",
                n,
            ),
        ),
    )
end

end # module
