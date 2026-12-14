"""
Local operators on a product of sites ``\\mathbf{C}^{d_1} \\otimes \\cdots \\otimes \\mathbf{C}^{d_p}``:
their algebra, the families that give one operator per site, and the usual matrices.
"""
module Operators

using DocStringExtensions: TYPEDEF, TYPEDFIELDS, TYPEDSIGNATURES
using LinearAlgebra: LinearAlgebra, Diagonal, UniformScaling, kron
using ..Basics

export LocalOperator, OperatorFamily, operator_parts, operator_families, embed
export spin_matrices, ladder_matrix, basis_state, basis_states

# ---------------------------------------------------------------------------------------
# Sites
# ---------------------------------------------------------------------------------------

function _check_dimensions(dims, context)
    isempty(dims) && throw(
        IncorrectArgument("no site"; suggestion="give one dimension per site", context)
    )
    all(≥(1), dims) || throw(
        IncorrectArgument(
            "the dimensions of the sites are $(_list(dims))";
            suggestion="a dimension is a positive integer",
            context,
        ),
    )
    return nothing
end

function _check_sites(sites, dims, context)
    p = length(dims)
    for s in sites
        1 ≤ s ≤ p || throw(
            IncorrectArgument(
                "there is no site $s";
                suggestion=p == 1 ? "the only site is 1" : "the sites are 1 to $p",
                context,
            ),
        )
    end
    allunique(sites) || throw(
        IncorrectArgument(
            "a site is repeated in $(_list(sites))";
            suggestion="give each site once",
            context,
        ),
    )
    return nothing
end

# one site, or several
_sites(s::Integer) = Int[s]
_sites(s) = collect(Int, s)

_list(v) = "(" * join(v, ", ") * ")"
_dimension(dims, sites) = prod(dims[s] for s in sites; init=1)

"""
$(TYPEDSIGNATURES)

The matrix `M`, which acts on `sites` in this order, as a matrix on the sites `target`:
tensored with identities on the sites added, and with its indices permuted. The order of a
matrix on the sites ``(a, b, \\dots)`` is that of `kron(A, B, …)`: the first site is the
slowest index. `dims` holds the dimensions of all the sites.
"""
function embed(M::AbstractMatrix, sites, target, dims)
    s, S, d = _sites(sites), _sites(target), collect(Int, dims)
    _check_dimensions(d, "embed")
    _check_sites(s, d, "embed")
    _check_sites(S, d, "embed")
    s ⊆ S || throw(
        IncorrectArgument(
            "$(_list(s)) is not in $(_list(S))";
            suggestion="give sites that are among the target sites",
            context="embed",
        ),
    )
    _check_size(M, s, d, "embed")
    return _embed(M, s, S, d)
end

# The sites are checked. `index[a, r]` is the index, on the sites S, of the basis vector whose
# index is a on the sites s and r on the other ones; M acts on a only.
function _embed(M::AbstractMatrix, s::Vector{Int}, S::Vector{Int}, d::Vector{Int})
    s == S && return Matrix(M)
    rest = setdiff(S, s)
    from = [s; rest]
    m, n = _dimension(d, s), _dimension(d, S)
    k = n ÷ m
    # the step in the order of S of each site of `from`; the first site is the slowest index
    steps = Int[_dimension(d, S[(findfirst(==(a), S)::Int + 1):end]) for a in from]
    index = Matrix{Int}(undef, m, k)
    for r in 1:k, a in 1:m
        left, i = (a - 1) * k + (r - 1), 1
        for l in length(from):-1:1
            left, digit = divrem(left, d[from[l]])
            i += digit * steps[l]
        end
        index[a, r] = i
    end
    K = zeros(eltype(M), n, n)
    for r in 1:k, b in 1:m, a in 1:m
        K[index[a, r], index[b, r]] = M[a, b]
    end
    return K
end

function _check_size(M, sites, dims, context)
    n = _dimension(dims, sites)
    size(M) == (n, n) || throw(
        IncorrectArgument(
            "the matrix is $(size(M, 1)) × $(size(M, 2)), and the sites $(_list(sites)) " *
            "have dimensions $(_list(dims[sites])), hence $n × $n";
            got="$(size(M, 1)) × $(size(M, 2))",
            expected="$n × $n",
            suggestion="give a matrix of the dimension of the sites",
            context,
        ),
    )
    return nothing
end

# ---------------------------------------------------------------------------------------
# Local operators
# ---------------------------------------------------------------------------------------

"""
$(TYPEDEF)

A sum of matrices, each on a few sites and tensored with identities on the others. The full
matrix is never formed, except by `Matrix(P)`.

`LocalOperator(dims, sites, M)` is the matrix `M` on `sites` (an integer, or several in any
order), in the order `kron(site, site, …)`. Operators on the same sites are combined with
`+`, `-`, `*`, `/`, `'` and `^`. A number `c` added to an operator stands for `c` times the
identity: its part has no site.

$(TYPEDFIELDS)
"""
struct LocalOperator{C<:Complex}
    "dimensions of all the sites"
    dims::Vector{Int}
    "matrices, by set of sites (sorted, each set once), in the order in which they appear"
    parts::Vector{Pair{Vector{Int},Matrix{C}}}
end

# the arguments of a wrong type
_refuse(reason, suggestion, context) = throw(IncorrectArgument(reason; suggestion, context))

function LocalOperator(dims, sites, M::AbstractMatrix{<:Number})
    d, s = collect(Int, dims), _sites(sites)
    _check_dimensions(d, "LocalOperator")
    _check_sites(s, d, "LocalOperator")
    _check_size(M, s, d, "LocalOperator")
    C = complex(float(eltype(M)))
    S = sort(s)
    return LocalOperator{C}(d, [S => _embed(Matrix{C}(M), s, S, d)])
end

"""
$(TYPEDSIGNATURES)

The parts of a local operator: a vector of pairs `sites => matrix`, with the sites sorted and
each set of sites once. A multiple of the identity has no site and a 1 × 1 matrix.
"""
operator_parts(P::LocalOperator) = [copy(s) => copy(M) for (s, M) in P.parts]

function _convert(::Type{C}, P::LocalOperator) where {C}
    return Pair{Vector{Int},Matrix{C}}[s => convert(Matrix{C}, M) for (s, M) in P.parts]
end

# Adds M on the sites s to the parts, without changing the matrices that they hold.
function _add!(parts::Vector{Pair{Vector{Int},Matrix{C}}}, s, M) where {C}
    k = findfirst(p -> first(p) == s, parts)
    if isnothing(k)
        push!(parts, s => M)
    else
        parts[k] = s => last(parts[k]) + M
    end
    return parts
end

function _check_same(P::LocalOperator, Q::LocalOperator)
    P.dims == Q.dims || throw(
        IncorrectArgument(
            "the operators act on different sites, of dimensions $(_list(P.dims)) and " *
            "$(_list(Q.dims))";
            suggestion="combine operators on the same sites",
            context="local operators",
        ),
    )
    return nothing
end

function Base.:+(P::LocalOperator{A}, Q::LocalOperator{B}) where {A,B}
    _check_same(P, Q)
    C = promote_type(A, B)
    parts = _convert(C, P)
    for (s, M) in _convert(C, Q)
        _add!(parts, s, M)
    end
    return LocalOperator{C}(P.dims, parts)
end

function Base.:*(P::LocalOperator{A}, Q::LocalOperator{B}) where {A,B}
    _check_same(P, Q)
    C = promote_type(A, B)
    parts = Pair{Vector{Int},Matrix{C}}[]
    for (s, M) in P.parts, (r, N) in Q.parts
        S = sort!(union(s, r))
        _add!(parts, S, Matrix{C}(_embed(M, s, S, P.dims) * _embed(N, r, S, P.dims)))
    end
    return LocalOperator{C}(P.dims, parts)
end

function Base.:*(c::Number, P::LocalOperator{A}) where {A}
    C = promote_type(A, complex(float(typeof(c))))
    return LocalOperator{C}(
        P.dims, Pair{Vector{Int},Matrix{C}}[s => c * M for (s, M) in P.parts]
    )
end
Base.:*(P::LocalOperator, c::Number) = c * P

function Base.:/(P::LocalOperator{A}, c::Number) where {A}
    C = promote_type(A, complex(float(typeof(c))))
    return LocalOperator{C}(
        P.dims, Pair{Vector{Int},Matrix{C}}[s => M / c for (s, M) in P.parts]
    )
end

Base.:+(P::LocalOperator) = P
function Base.:-(P::LocalOperator{C}) where {C}
    return LocalOperator{C}(
        P.dims, Pair{Vector{Int},Matrix{C}}[s => -M for (s, M) in P.parts]
    )
end
Base.:-(P::LocalOperator, Q::LocalOperator) = P + (-Q)

# Numbers, and `I`, as multiples of the identity
function _identity(P::LocalOperator, c::Number)
    C = complex(float(typeof(c)))
    return LocalOperator{C}(P.dims, [Int[] => fill(C(c), 1, 1)])
end
Base.:+(P::LocalOperator, c::Number) = P + _identity(P, c)
Base.:+(c::Number, P::LocalOperator) = _identity(P, c) + P
Base.:-(P::LocalOperator, c::Number) = P + _identity(P, -c)
Base.:-(c::Number, P::LocalOperator) = _identity(P, c) - P
Base.:+(P::LocalOperator, J::UniformScaling) = P + J.λ
Base.:+(J::UniformScaling, P::LocalOperator) = J.λ + P
Base.:-(P::LocalOperator, J::UniformScaling) = P - J.λ
Base.:-(J::UniformScaling, P::LocalOperator) = J.λ - P

Base.:*(P::LocalOperator, J::UniformScaling) = P * J.λ
Base.:*(J::UniformScaling, P::LocalOperator) = J.λ * P
Base.:/(P::LocalOperator, J::UniformScaling) = P / J.λ

# a matrix does not say its sites
for op in (:+, :-, :*, :/)
    @eval Base.$op(::LocalOperator, M::AbstractMatrix) = _no_sites(M)
    @eval Base.$op(M::AbstractMatrix, ::LocalOperator) = _no_sites(M)
end
function _no_sites(M)
    return _refuse(
        "a local operator is combined with a matrix $(size(M, 1)) × $(size(M, 2)), whose sites are not given",
        "write LocalOperator(dims, sites, M) for the matrix",
        "local operators",
    )
end
function Base.:/(
    ::Union{Number,AbstractVector,UniformScaling,LocalOperator}, ::LocalOperator
)
    return _no_power(-1)
end

Base.one(P::LocalOperator{C}) where {C} = _identity(P, one(C))

function Base.adjoint(P::LocalOperator{C}) where {C}
    return LocalOperator{C}(
        P.dims, Pair{Vector{Int},Matrix{C}}[s => Matrix(M') for (s, M) in P.parts]
    )
end

function Base.:^(P::LocalOperator, k::Integer)
    k ≥ 0 || _no_power(k)
    Q = one(P)
    for _ in 1:k
        Q = Q * P
    end
    return Q
end
Base.:^(::LocalOperator, k::Number) = _no_power(k)
Base.inv(::LocalOperator) = _no_power(-1)     # Julia calls it for `P^-1`

function _no_power(k)
    return throw(
        IncorrectArgument(
            "the power $k of an operator is not defined";
            suggestion="the power is a nonnegative integer",
            context="local operators",
        ),
    )
end

# The order of the parts does not matter.
function Base.:(==)(P::LocalOperator, Q::LocalOperator)
    return P.dims == Q.dims && Dict(P.parts) == Dict(Q.parts)
end
function Base.hash(P::LocalOperator, h::UInt)
    # no -0.0, which is equal to 0.0 and has another hash
    parts = Dict(s => M .+ zero(eltype(M)) for (s, M) in P.parts)
    return hash(parts, hash(P.dims, hash(:LocalOperator, h)))
end

"""
$(TYPEDSIGNATURES)

The full matrix of a local operator, of size ``\\prod_a d_a``, in the order
`kron(site 1, site 2, …)`. For tests and small cases.
"""
function Base.Matrix(P::LocalOperator{C}) where {C}
    all_sites = collect(1:length(P.dims))
    n = prod(big, P.dims)
    bytes = n^2 * sizeof(C)
    bytes ≤ Sys.total_memory() || _refuse(
        "the matrix is $n × $n, and takes more than the memory of the machine",
        "use the parts of the operator, operator_parts(P)",
        "Matrix",
    )
    n = Int(n)
    H = zeros(C, n, n)
    for (s, M) in P.parts
        H .+= _embed(M, s, all_sites, P.dims)
    end
    return H
end

function Base.show(io::IO, P::LocalOperator)
    print(io, "LocalOperator on sites of dimensions ", _list(P.dims), ", with ")
    k = length(P.parts)
    print(io, k == 1 ? "1 part" : "$k parts")
    k == 0 || print(
        io, ": ", join((isempty(s) ? "identity" : _list(s) for (s, _) in P.parts), ", ")
    )
    return nothing
end

# ---------------------------------------------------------------------------------------
# Families
# ---------------------------------------------------------------------------------------

"""
$(TYPEDEF)

An operator that can be placed on any site: `Z[a]` is the operator `Z` on the site `a`.

The source is a function of the dimension, such as `ladder_matrix`, evaluated at the
dimension of the site (hence the same name is a spin 1/2 on a site of dimension 2 and a spin
1 on a site of dimension 3), or a matrix, which fits only the sites of its size. A matrix on
several sites is placed with `W[a, b]`, in the order `kron(site a, site b)`.

$(TYPEDFIELDS)
"""
struct OperatorFamily{F}
    "dimensions of all the sites"
    dims::Vector{Int}
    "a matrix, or a function of the dimension that returns a matrix"
    source::F
    function OperatorFamily(dims, source::F) where {F}
        d = collect(Int, dims)
        _check_dimensions(d, "OperatorFamily")
        return new{F}(d, source)
    end
end

# Component i of a function of the dimension that returns several matrices
struct Component{F}
    f::F
    count::Int
    i::Int
end
function (c::Component)(d)
    Ms = c.f(d)
    (Ms isa Tuple && length(Ms) == c.count) || throw(
        IncorrectArgument(
            "$(c.count) names are given for " *
            (Ms isa Tuple ? "$(length(Ms)) matrices" : "one matrix");
            suggestion="give as many names as matrices",
            context="operators",
        ),
    )
    return Ms[c.i]
end

"""
$(TYPEDSIGNATURES)

The `k` families given by a function of the dimension that returns a tuple of `k` matrices:
`X, Y, Z = operator_families([3, 2], spin_matrices, 3)`.
"""
function operator_families(dims, f, k::Integer)
    return ntuple(i -> OperatorFamily(dims, Component(f, Int(k), i)), k)
end

_matrix(M::AbstractMatrix, dims, sites) = M
function _matrix(f, dims, sites)
    length(sites) == 1 || throw(
        IncorrectArgument(
            "a function of the dimension gives an operator on one site, not on $(_list(sites))";
            suggestion="write a product, as `Z[1]*Z[2]`",
            context="operators",
        ),
    )
    M = f(dims[only(sites)])
    M isa Tuple && throw(
        IncorrectArgument(
            "1 name is given for $(length(M)) matrices";
            suggestion="give as many names as matrices",
            context="operators",
        ),
    )
    M isa AbstractMatrix || throw(
        IncorrectArgument(
            "the function of an operator returns a $(typeof(M)), not a matrix";
            got="a $(typeof(M))",
            expected="a matrix",
            suggestion="make the function return a matrix",
            context="operators",
        ),
    )
    return M
end

function Base.getindex(F::OperatorFamily, site::Integer, sites::Integer...)
    s = Int[site, sites...]
    _check_sites(s, F.dims, "operators")
    return LocalOperator(F.dims, s, _matrix(F.source, F.dims, s))
end

# ---------------------------------------------------------------------------------------
# Usual matrices and states
# ---------------------------------------------------------------------------------------

function _check_dimension(d, context)
    d ≥ 1 || throw(
        IncorrectArgument(
            "the dimension is $d"; suggestion="it is a positive integer", context
        ),
    )
    return nothing
end

"""
    spin_matrices([T=Float64], d) -> (X, Y, Z)

Spin matrices of size `d`, for the spin ``S = (d - 1)/2``: spin 1/2 for `d = 2`, spin 1 for
`d = 3`. The basis is ordered by decreasing ``m = S, S - 1, \\dots, -S``, the eigenvalues of
``Z``.

They are Hermitian, with trace 0 and ``[X, Y] = iZ``, so ``-iX``, ``-iY`` and ``-iZ`` are in
``\\mathfrak{su}(d)``. For `d = 2`, they are the Pauli matrices *divided by 2*.
"""
function spin_matrices(::Type{T}, d::Integer) where {T<:AbstractFloat}
    _check_dimension(d, "spin_matrices")
    X, Y, Z = (zeros(Complex{T}, d, d) for _ in 1:3)
    for k in 1:d
        Z[k, k] = T(d + 1 - 2k) / 2
    end
    for k in 1:(d - 1)
        # ⟨m + 1| S₊ |m⟩² = S(S + 1) - m(m + 1) = k(d - k), for m = S - k
        c = sqrt(T(k * (d - k))) / 2
        X[k, k + 1] = X[k + 1, k] = c
        Y[k, k + 1] = Complex(zero(T), -c)
        Y[k + 1, k] = Complex(zero(T), c)
    end
    return X, Y, Z
end
spin_matrices(d::Integer) = spin_matrices(Float64, d)
spin_matrices(d) = _not_a_dimension(d, "spin_matrices")
spin_matrices(::Type{<:AbstractFloat}, d) = _not_a_dimension(d, "spin_matrices")
function _not_a_dimension(d, context)
    return _refuse("the dimension is $(repr(d))", "it is a positive integer", context)
end

"""
    ladder_matrix([T=Float64], d) -> a

Annihilation operator of an oscillator truncated to `d` levels, in the basis
``|0\\rangle, |1\\rangle, \\dots``: ``a\\,|k\\rangle = \\sqrt{k}\\,|k - 1\\rangle``. The number
operator is `a' * a`.
"""
function ladder_matrix(::Type{T}, d::Integer) where {T<:AbstractFloat}
    _check_dimension(d, "ladder_matrix")
    a = zeros(Complex{T}, d, d)
    for k in 1:(d - 1)
        a[k, k + 1] = sqrt(T(k))
    end
    return a
end
ladder_matrix(d::Integer) = ladder_matrix(Float64, d)
ladder_matrix(d) = _not_a_dimension(d, "ladder_matrix")
ladder_matrix(::Type{<:AbstractFloat}, d) = _not_a_dimension(d, "ladder_matrix")

function _basis_index(dims, levels, context)
    length(levels) == length(dims) || throw(
        IncorrectArgument(
            "$(_list(levels)) has $(length(levels)) levels, for $(length(dims)) sites";
            suggestion="give one level per site",
            context,
        ),
    )
    k = 0
    for (a, (l, d)) in enumerate(zip(levels, dims))
        l isa Integer || _refuse(
            "the level of the site $a is $(repr(l))",
            "a level is an integer, from 0",
            context,
        )
        0 ≤ l < d || throw(
            IncorrectArgument(
                "there is no level $l on site $a, of dimension $d";
                suggestion="the levels are 0 to $(d - 1)",
                context,
            ),
        )
        k = k * d + l
    end
    return k + 1
end

"""
$(TYPEDSIGNATURES)

The basis state with the given level on each site, as a vector. The levels start from 0, as
in ``|01\\rangle``: `basis_state([2, 2], (0, 1))`.
"""
function basis_state(dims, levels)
    _check_dimensions(dims, "basis_state")
    e = zeros(ComplexF64, prod(dims))
    e[_basis_index(dims, levels, "basis_state")] = 1
    return e
end

"""
$(TYPEDSIGNATURES)

Several basis states, the columns of a matrix: `basis_states([3, 3], [(0, 0), (0, 1)])`. See
`basis_state`.
"""
function basis_states(dims, list)
    _check_dimensions(dims, "basis_states")
    E = zeros(ComplexF64, prod(dims), length(list))
    for (c, levels) in enumerate(list)
        E[_basis_index(dims, levels, "basis_states"), c] = 1
    end
    return E
end

end # module Operators
