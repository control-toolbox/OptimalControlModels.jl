"""
Trajectories: functions of the time with the values of one argument (state, control,
costate) or of the multipliers of a block of path constraints, evaluated at a time, on a
vector of times, or in place. Used by the solutions of a model.
"""
module Trajectories

using DocStringExtensions: TYPEDEF, TYPEDFIELDS, TYPEDSIGNATURES
using ..Basics: Basics, IncorrectArgument, value_size

export AbstractInterpolation, Linear, PiecewiseConstant
export AbstractTrajectory, FunctionTrajectory, ConstantTrajectory, SampledTrajectory
export SelectedTrajectory
export time_grid, interpolation, domain, with_domain, value_at, value_at!

# ---------------------------------------------------------------------------------------
# Interpolations

"""
$(TYPEDEF)

Abstract type of the interpolation of a `SampledTrajectory` between the nodes of its
grid. A new interpolation is a subtype with a method of `interpolate`.
"""
abstract type AbstractInterpolation end

"""
$(TYPEDEF)

Linear interpolation between two nodes.
"""
struct Linear <: AbstractInterpolation end

"""
$(TYPEDEF)

Piecewise-constant interpolation, continuous from the right: the value at a node holds
until the next node.
"""
struct PiecewiseConstant <: AbstractInterpolation end

# ---------------------------------------------------------------------------------------
# Trajectories

"""
$(TYPEDEF)

Abstract type of a trajectory with values of dimension `N`: a number when `N == 1`, a
vector of length `N` otherwise. For values that are arrays, `N` is their size, a tuple:
`AbstractTrajectory{(4, 2)}` has values that are `4 × 2` matrices. A trajectory `X` is
evaluated as `X(t)` (at a time), `X(ts)` (on a vector of times: a vector when `N == 1`,
otherwise an array with one more dimension, the last one, for the times: an
`N × length(ts)` matrix for vector values) and `X(out, ts)` or `X(out, t)` (in place). A trajectory has a domain, an
interval of times outside of which it throws a `DomainError` (see `domain`).

A new trajectory is a subtype with methods of `domain`, `with_domain` and of the
internal function `value_at` (the value at a time of the domain), or `value_at!` (in
place) for vector values.
"""
abstract type AbstractTrajectory{N} end

Basics.dimension(X::AbstractTrajectory) = prod(value_size(X))

# the size of the values: `()` for a number
Basics.value_size(::AbstractTrajectory{N}) where {N} = _size(N)
_size(n::Int) = n == 1 ? () : (n,)
_size(sz::Tuple) = sz

# the parameter of a trajectory with values of size `sz`
_parameter(::Tuple{}) = 1
_parameter(sz::Tuple{Int}) = sz[1] == 1 ? sz : sz[1]
_parameter(sz::Tuple) = sz

"""
$(TYPEDEF)

A trajectory given by a function of the time, `f(t)`, with values of dimension `N`.

$(TYPEDFIELDS)
"""
struct FunctionTrajectory{N,F,T<:Real} <: AbstractTrajectory{N}
    "the function of the time"
    f::F
    "the domain, `(a, b)`"
    domain::Tuple{T,T}
end

"""
$(TYPEDSIGNATURES)

The trajectory `t -> f(t)`, with values of dimension `n`, on the domain `(a, b)`
(the whole real line by default).
"""
function FunctionTrajectory(f, n::Integer; domain::Tuple{Real,Real}=(-Inf, Inf))
    _check_dimension(n, "FunctionTrajectory")
    a, b = _check_domain(domain, "FunctionTrajectory")
    return FunctionTrajectory{Int(n),typeof(f),typeof(a)}(f, (a, b))
end

"""
$(TYPEDSIGNATURES)

The trajectory `t -> f(t)`, whose values are arrays of size `sz` (numbers for `()`), on
the domain `(a, b)`.
"""
function FunctionTrajectory(
    f, sz::Tuple{Vararg{Integer}}; domain::Tuple{Real,Real}=(-Inf, Inf)
)
    foreach(n -> _check_dimension(n, "FunctionTrajectory"), sz)
    a, b = _check_domain(domain, "FunctionTrajectory")
    N = _parameter(map(Int, sz))
    return FunctionTrajectory{N,typeof(f),typeof(a)}(f, (a, b))
end

"""
$(TYPEDEF)

A trajectory with one value for all times.

$(TYPEDFIELDS)
"""
struct ConstantTrajectory{N,V,T<:Real} <: AbstractTrajectory{N}
    "the value: a number when `N == 1`, an array otherwise"
    value::V
    "the domain, `(a, b)`"
    domain::Tuple{T,T}
end

"""
$(TYPEDSIGNATURES)

The constant trajectory of value `value` (a number, a vector of length at least 2, or an
array with more dimensions), on the domain `(a, b)` (the whole real line by default).
"""
function ConstantTrajectory(value; domain::Tuple{Real,Real}=(-Inf, Inf))
    a, b = _check_domain(domain, "ConstantTrajectory")
    if value isa Number
        return ConstantTrajectory{1,typeof(value),typeof(a)}(value, (a, b))
    elseif value isa AbstractVector{<:Number}
        n = length(value)
        n ≥ 2 || throw(
            IncorrectArgument(
                "the value of a trajectory of dimension 1 is a number";
                got="a vector of length $n",
                expected="a number, or a vector of length at least 2",
                suggestion="pass the number itself (DIM1)",
                context="ConstantTrajectory",
            ),
        )
        v = collect(value)
        return ConstantTrajectory{n,typeof(v),typeof(a)}(v, (a, b))
    elseif value isa AbstractArray{<:Number} && !isempty(value)
        v = collect(value)
        return ConstantTrajectory{_parameter(size(v)),typeof(v),typeof(a)}(v, (a, b))
    end
    return throw(
        IncorrectArgument(
            "the value of a constant trajectory is a number or an array of numbers";
            got=string(typeof(value)),
            expected="Number or a nonempty AbstractArray{<:Number}",
            context="ConstantTrajectory",
        ),
    )
end

"""
$(TYPEDEF)

A trajectory given by its values at the nodes of a grid, interpolated between them.
Between the end of the domain and the nearest node, the value at that node holds.

$(TYPEDFIELDS)
"""
struct SampledTrajectory{N,I<:AbstractInterpolation,T<:Real,V<:AbstractArray} <:
       AbstractTrajectory{N}
    "the grid, increasing"
    grid::Vector{T}
    "the values: a vector when `N == 1`, otherwise an array whose last dimension is that of
    the grid (an `N × length(grid)` matrix for vector values)"
    values::V
    "the interpolation"
    interpolation::I
    "the domain, `(a, b)`, which contains the grid"
    domain::Tuple{T,T}
end

"""
$(TYPEDSIGNATURES)

The trajectory of values `values` at the nodes of `grid`, increasing: a vector of the
length of the grid (dimension 1), a matrix with one column per node (vector values), or
an array whose last dimension is that of the grid (values that are arrays). The domain is
the interval of the grid by default; it must contain the grid. The size of a value is read
from `values`; given as `size`, it is checked, and `size=(1,)` is the only way to have
vectors of length 1, with a `1 × length(grid)` matrix.
"""
function SampledTrajectory(
    grid::AbstractVector{<:Real},
    values::AbstractArray{<:Number};
    interpolation::AbstractInterpolation=Linear(),
    domain::Union{Nothing,Tuple{Real,Real}}=nothing,
    size::Union{Nothing,Tuple{Vararg{Integer}}}=nothing,
)
    ctx = "SampledTrajectory"
    K = length(grid)
    K ≥ 1 || throw(IncorrectArgument("the grid is empty"; context=ctx))
    for k in 1:(K - 1)
        grid[k] < grid[k + 1] || throw(
            IncorrectArgument(
                "the grid is not increasing";
                got="grid[$k] = $(grid[k]) ≥ grid[$(k + 1)] = $(grid[k + 1])",
                expected="grid[k] < grid[k + 1] for every k",
                suggestion="sort the grid and remove repeated times; " *
                           "it is never sorted in silence",
                context=ctx,
            ),
        )
    end
    given = Base.size(values)
    isempty(given) && throw(
        IncorrectArgument(
            "the values are not a vector or an array with one value per node";
            got="an array of dimension 0",
            expected="$K values along the last dimension",
            context=ctx,
        ),
    )
    # in dimension 1, the values are a vector, unless the size says otherwise
    if size === nothing && length(given) == 2 && given[1] == 1
        throw(
            IncorrectArgument(
                "the values of a trajectory of dimension 1 are a vector";
                got="a 1 × $(given[2]) matrix",
                expected="a vector of length $K",
                suggestion="pass vec(values) (DIM1)",
                context=ctx,
            ),
        )
    end
    sz = size === nothing ? Base.front(given) : map(Int, size)
    (given == (sz..., K) && all(≥(1), sz)) || throw(
        IncorrectArgument(
            "the values do not match the grid";
            got=if length(given) == 1
                "$(given[1]) values"
            else
                "an array of size $(join(given, " × "))"
            end,
            expected=if isempty(sz)
                "$K values, one per node"
            elseif length(sz) == 1
                "one column per node, size $(sz[1]) × $K"
            else
                "the nodes along the last dimension, size $(join((sz..., K), " × "))"
            end,
            context=ctx,
        ),
    )
    N = _parameter(sz)
    vals = float.(Array(values))
    g = float.(collect(grid))
    T = eltype(g)
    if domain === nothing
        a, b = first(g), last(g)
    else
        a0, b0 = _check_domain(domain, ctx)
        a, b = T(a0), T(b0)
        (_inside(first(g), a, b) && _inside(last(g), a, b)) || throw(
            IncorrectArgument(
                "the grid is not inside the domain";
                got="grid from $(first(g)) to $(last(g))",
                expected="inside [$a, $b], up to rounding",
                context=ctx,
            ),
        )
    end
    I = typeof(interpolation)
    return SampledTrajectory{N,I,T,typeof(vals)}(g, vals, interpolation, (a, b))
end

"""
$(TYPEDEF)

The components `rows` of a trajectory with vector values: a number when there is one
row. It shares the domain of its parent.

$(TYPEDFIELDS)
"""
struct SelectedTrajectory{N,X<:AbstractTrajectory} <: AbstractTrajectory{N}
    "the trajectory"
    parent::X
    "the components selected"
    rows::Vector{Int}
end

"""
$(TYPEDSIGNATURES)

The components `rows` of the trajectory `X`, of dimension at least 2.
"""
function SelectedTrajectory(
    X::AbstractTrajectory{M}, rows::AbstractVector{<:Integer}
) where {M}
    r = collect(Int, rows)
    (M isa Int && M ≥ 2 && !isempty(r) && all(i -> 1 ≤ i ≤ M, r)) || throw(
        IncorrectArgument(
            "the rows are not components of the trajectory";
            got=string(r),
            expected="indices of components, for a trajectory with vector values",
            context="SelectedTrajectory",
        ),
    )
    return SelectedTrajectory{length(r),typeof(X)}(X, r)
end

# ---------------------------------------------------------------------------------------
# Getters

"""
$(TYPEDSIGNATURES)

The domain `(a, b)` of a trajectory: it throws a `DomainError` at a time outside
`[a - δ, b + δ]`, where `δ = 8 eps(max(|a|, |b|, 1))` for finite ends.
"""
domain(X::AbstractTrajectory) = X.domain
domain(X::SelectedTrajectory) = domain(X.parent)

"""
$(TYPEDSIGNATURES)

The same trajectory on the domain `(a, b)`. For a sampled trajectory, the domain must
contain the grid.
"""
function with_domain(X::FunctionTrajectory{N}, d::Tuple{Real,Real}) where {N}
    a, b = _check_domain(d, "with_domain")
    return FunctionTrajectory{N,typeof(X.f),typeof(a)}(X.f, (a, b))
end
function with_domain(X::ConstantTrajectory{N}, d::Tuple{Real,Real}) where {N}
    a, b = _check_domain(d, "with_domain")
    return ConstantTrajectory{N,typeof(X.value),typeof(a)}(X.value, (a, b))
end
function with_domain(X::SelectedTrajectory, d::Tuple{Real,Real})
    return SelectedTrajectory(with_domain(X.parent, d), X.rows)
end
function with_domain(X::SampledTrajectory, d::Tuple{Real,Real})
    return SampledTrajectory(
        X.grid, X.values; interpolation=X.interpolation, domain=d, size=value_size(X)
    )
end

"""
$(TYPEDSIGNATURES)

The grid of a sampled trajectory, as stored; `nothing` for another trajectory.
"""
time_grid(X::SampledTrajectory) = X.grid
time_grid(::AbstractTrajectory) = nothing

"""
$(TYPEDSIGNATURES)

The interpolation of a sampled trajectory; `nothing` for another trajectory.
"""
interpolation(X::SampledTrajectory) = X.interpolation
interpolation(::AbstractTrajectory) = nothing

"""
$(TYPEDSIGNATURES)

The values of a sampled trajectory at the nodes of its grid, as stored.
"""
Base.values(X::SampledTrajectory) = X.values

# ---------------------------------------------------------------------------------------
# Evaluation

"""
    value_at(X, t)

The value of the trajectory `X` at a time `t` of its domain, checked before the call: a
number for a trajectory of dimension 1, an array of its size otherwise. A new trajectory type adds a
method.
"""
function value_at end
value_at(X::FunctionTrajectory, t) = X.f(t)
value_at(X::ConstantTrajectory{1}, t) = X.value
value_at(X::ConstantTrajectory, t) = copy(X.value)
function value_at(X::SampledTrajectory{1}, t)
    return _interp_scalar(X.interpolation, X.grid, X.values, t)
end
function value_at(X::SampledTrajectory, t)
    T = promote_type(eltype(X.values), typeof(float(t)))
    out = Array{T}(undef, value_size(X))
    value_at!(out, X, t)
    return out
end

value_at(X::SelectedTrajectory{1}, t) = value_at(X.parent, t)[X.rows[1]]
value_at(X::SelectedTrajectory, t) = value_at(X.parent, t)[X.rows]

"""
    value_at!(out, X, t)

The value of the trajectory `X`, whose values are arrays, at a time `t` of its domain, written
into `out`. By default, from `value_at`; a new trajectory type may add a method that does
not allocate.
"""
value_at!(out, X::AbstractTrajectory, t) = (out.=value_at(X, t); out)
value_at!(out, X::ConstantTrajectory, t) = (out.=X.value; out)
function value_at!(out, X::SampledTrajectory, t)
    return _interp_value!(out, X.interpolation, X.grid, X.values, t)
end

# index of the interval [g[i], g[i+1]) that holds t, clamped to 1:K
function _bracket(g, t)
    i = searchsortedlast(g, t)
    return clamp(i, 1, length(g))
end

function _interp_scalar(::PiecewiseConstant, g, v, t)
    return v[_bracket(g, t)]
end
function _interp_scalar(::Linear, g, v, t)
    K = length(g)
    t ≤ g[1] && return v[1] + zero(t) * zero(v[1])
    t ≥ g[K] && return v[K] + zero(t) * zero(v[K])
    i = _bracket(g, t)
    w = (t - g[i]) / (g[i + 1] - g[i])
    return v[i] + w * (v[i + 1] - v[i])
end
# the value at the node i is the part (i - 1) L + 1, …, i L of the values
function _node!(out, v, i, L)
    o = (i - 1) * L
    @inbounds for r in 1:L
        out[r] = v[o + r]
    end
    return out
end
function _interp_value!(out, ::PiecewiseConstant, g, v, t)
    return _node!(out, v, _bracket(g, t), length(v) ÷ length(g))
end
function _interp_value!(out, ::Linear, g, v, t)
    K = length(g)
    L = length(v) ÷ K
    t ≤ g[1] && return _node!(out, v, 1, L)
    t ≥ g[K] && return _node!(out, v, K, L)
    i = _bracket(g, t)
    w = (t - g[i]) / (g[i + 1] - g[i])
    o = (i - 1) * L
    @inbounds for r in 1:L
        out[r] = v[o + r] + w * (v[o + L + r] - v[o + r])
    end
    return out
end

# whether t lies in [a - δ, b + δ]
function _inside(t, a, b)
    δ = _tolerance(a, b)
    return (a - δ ≤ t) && (t ≤ b + δ)
end
function _tolerance(a, b)
    (isfinite(a) && isfinite(b)) || return zero(float(promote_type(typeof(a), typeof(b))))
    m = max(abs(a), abs(b), one(a))
    return 8 * eps(float(m))
end

@noinline function _domain_error(X, t)
    a, b = domain(X)
    throw(DomainError(t, "the time is outside the domain [$a, $b] of the trajectory"))
end
@inline function _check_time(X, t)
    a, b = domain(X)
    _inside(t, a, b) || _domain_error(X, t)
    return nothing
end

(X::AbstractTrajectory)(t::Real) = (_check_time(X, t); value_at(X, t))

function (X::AbstractTrajectory{1})(ts::AbstractVector{<:Real})
    return [X(t) for t in ts]
end
function (X::AbstractTrajectory)(ts::AbstractVector{<:Real})
    K = length(ts)
    sz = value_size(X)
    K == 0 && return Array{Float64}(undef, sz..., 0)
    first_value = X(first(ts))
    out = Array{eltype(first_value)}(undef, sz..., K)
    _slice(out, X, 1) .= first_value
    for (k, t) in enumerate(ts)
        k == 1 && continue
        _check_time(X, t)
        value_at!(_slice(out, X, k), X, t)
    end
    return out
end

# the value number k of batched values
@inline function _slice(out, ::AbstractTrajectory{N}, k) where {N}
    return view(out, ntuple(_ -> Colon(), Val(length(_size(N))))..., k)
end

function (X::AbstractTrajectory{1})(out::AbstractVector, ts::AbstractVector{<:Real})
    _check_size(out, (length(ts),))
    for k in eachindex(ts)
        out[k] = X(ts[k])
    end
    return out
end
function (X::AbstractTrajectory)(out::AbstractArray, ts::AbstractVector{<:Real})
    _check_size(out, (value_size(X)..., length(ts)))
    for (k, t) in enumerate(ts)
        _check_time(X, t)
        value_at!(_slice(out, X, k), X, t)
    end
    return out
end
function (X::AbstractTrajectory{N})(out::AbstractArray, t::Real) where {N}
    N === 1 && throw(
        IncorrectArgument(
            "a trajectory of dimension 1 has scalar values";
            suggestion="call X(t)",
            context="in-place evaluation",
        ),
    )
    _check_size(out, value_size(X))
    _check_time(X, t)
    return value_at!(out, X, t)
end

function _check_size(out, sz)
    size(out) == sz || throw(
        IncorrectArgument(
            "the output array has the wrong size";
            got=string(size(out)),
            expected=string(sz),
            context="in-place evaluation of a trajectory",
        ),
    )
    return nothing
end

# ---------------------------------------------------------------------------------------
# Checks of the constructors

function _check_dimension(n, ctx)
    n ≥ 1 || throw(
        IncorrectArgument(
            "the dimension of a trajectory is at least 1"; got=string(n), context=ctx
        ),
    )
    return nothing
end

function _check_domain(d, ctx)
    a, b = promote(float(d[1]), float(d[2]))
    (isnan(a) || isnan(b) || a > b) && throw(
        IncorrectArgument(
            "the domain is not an interval";
            got="($(d[1]), $(d[2]))",
            expected="(a, b) with a ≤ b",
            context=ctx,
        ),
    )
    return a, b
end

end
