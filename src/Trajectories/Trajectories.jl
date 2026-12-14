"""
Trajectories: functions of the time with the values of one argument (state, control,
costate) or of the multipliers of a block of path constraints, evaluated at a time, on a
vector of times, or in place. Used by the solutions of a model.
"""
module Trajectories

using DocStringExtensions: TYPEDEF, TYPEDFIELDS, TYPEDSIGNATURES
using ..Basics: Basics, IncorrectArgument, NotImplemented, value_size

export AbstractInterpolation, Linear, PiecewiseConstant
export AbstractTrajectory, FunctionTrajectory, ConstantTrajectory, SampledTrajectory
export SelectedTrajectory
export time_grid, interpolation, domain, with_domain, value_at, value_at!

# ---------------------------------------------------------------------------------------
# Interpolations

"""
$(TYPEDEF)

Abstract type of the interpolation of a `SampledTrajectory` between the nodes of its
grid: `Linear` or `PiecewiseConstant`. The family is closed: a `SampledTrajectory` refuses
another subtype, and a producer with an interpolation of its own writes a trajectory type
(see `AbstractTrajectory`).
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

Abstract type of a trajectory. The parameter `N` is the size of its values, always a tuple:
`()` for numbers, `(n,)` for vectors of length `n`, `(n, k)` for `n × k` matrices. A
trajectory `X` is evaluated as `X(t)` (at a time), `X(ts)` (on a vector of times: an array
with one more dimension than the values, the last one, for the times, hence a vector for
numbers and an `n × length(ts)` matrix for vectors) and `X(out, ts)` or `X(out, t)` (in
place). A trajectory has a domain, an interval of times outside of which it throws a
`DomainError` (see `domain`).

A new trajectory is a subtype, as `struct MyTrajectory <: AbstractTrajectory{(2,)}`, with
methods of `domain`, `with_domain` and `value_at` (the value at a time of the domain), and
optionally of `value_at!` (the same in place, for values that are arrays).
"""
abstract type AbstractTrajectory{N} end

Basics.dimension(X::AbstractTrajectory) = prod(value_size(X))

# the size of the values: the parameter, checked since a type of a producer may have another
function Basics.value_size(X::AbstractTrajectory{N}) where {N}
    N isa Tuple{Vararg{Int}} || _bad_parameter(X, N)
    return N
end
@noinline function _bad_parameter(X, N)
    throw(
        IncorrectArgument(
            "the parameter of a trajectory type is not the size of its values";
            got="$(nameof(typeof(X))) <: AbstractTrajectory{$(repr(N))}",
            expected="a tuple of integers: () for a number, (n,) for a vector, " *
                     "(n, k) for a matrix",
            suggestion=if N isa Integer
                "declare it as a subtype of AbstractTrajectory{$(N == 1 ? () : (Int(N),))}"
            else
                nothing
            end,
            context="value_size",
        ),
    )
end

# the size of a value of dimension n: a number in dimension 1 (DIM1), a vector otherwise
vector_size(n::Integer) = n == 1 ? () : (Int(n),)

"""
$(TYPEDEF)

A trajectory given by a function of the time, `f(t)`, with values of size `N`.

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

The trajectory `t -> f(t)`, with values of dimension `n` (numbers for `n = 1`, vectors of
length `n` otherwise), on the domain `(a, b)` (the whole real line by default).
"""
function FunctionTrajectory(f, n::Integer; domain::Tuple{Real,Real}=(-Inf, Inf))
    _check_dimension(n, "FunctionTrajectory")
    return FunctionTrajectory(f, vector_size(n); domain)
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
    N = map(Int, sz)
    return FunctionTrajectory{N,typeof(f),typeof(a)}(f, (a, b))
end

"""
$(TYPEDEF)

A trajectory with one value for all times.

$(TYPEDFIELDS)
"""
struct ConstantTrajectory{N,V,T<:Real} <: AbstractTrajectory{N}
    "the value: a number when `N == ()`, an array of size `N` otherwise"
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
        return ConstantTrajectory{(),typeof(value),typeof(a)}(value, (a, b))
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
        return ConstantTrajectory{(n,),typeof(v),typeof(a)}(v, (a, b))
    elseif value isa AbstractArray{<:Number} && !isempty(value)
        v = collect(value)
        return ConstantTrajectory{size(v),typeof(v),typeof(a)}(v, (a, b))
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
    ConstantTrajectory{size}(value; domain)

The same trajectory, with the size of its value given in the type, `()` for a number or
`(n,)` for a vector of length `n`, so that the compiler knows it. An error when `value` has
another size.
"""
function ConstantTrajectory{N}(
    value::Union{Number,AbstractArray{<:Number}}; domain::Tuple{Real,Real}=(-Inf, Inf)
) where {N}
    _check_size(Val(N), "ConstantTrajectory")
    a, b = _check_domain(domain, "ConstantTrajectory")
    _same_size(Val(N), size(value), "ConstantTrajectory")
    v = value isa Number ? value : collect(value)
    return ConstantTrajectory{N,typeof(v),typeof(a)}(v, (a, b))
end

# a size given as a type parameter: a tuple of positive integers
function _check_size(::Val{N}, context) where {N}
    N isa Tuple{Vararg{Int}} && all(≥(1), N) || _throw_not_a_size(context)
    return nothing
end
# (not inlined: `juliac --trim=safe` refuses a `string` of constant strings only)
@noinline function _throw_not_a_size(context)
    return throw(
        IncorrectArgument(
            "the type parameter is not the size of a value";
            expected="a tuple of positive integers",
            suggestion="write () for numbers, (n,) for vectors of length n: " *
                       "$context{(2,)}(…)",
            context=context,
        ),
    )
end
function _same_size(::Val{N}, given, context) where {N}
    given == N || _throw_other_size(N, given, context)
    return nothing
end
@noinline function _throw_other_size(N, given, context)
    return throw(
        IncorrectArgument(
            "the values do not have the size given in the type";
            got=_tuple_text(given),
            expected=_tuple_text(N),
            context=context,
        ),
    )
end

# a size as Julia writes it (`join` of an empty tuple is refused by `juliac --trim=safe`)
_tuple_text(::Tuple{}) = "()"
_tuple_text(t::Tuple{Int}) = "($(t[1]),)"
_tuple_text(t::Tuple) = "($(join(t, ", ")))"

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
    "the values: an array of size `(N..., length(grid))`, the nodes along the last dimension
    (a vector for numbers, a matrix with one column per node for vectors)"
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
vectors of length 1, with a `1 × length(grid)` matrix. The interpolation is `Linear()` or
`PiecewiseConstant()`.
"""
function SampledTrajectory(
    grid::AbstractVector{<:Real},
    values::AbstractArray{<:Number};
    interpolation::AbstractInterpolation=Linear(),
    domain::Union{Nothing,Tuple{Real,Real}}=nothing,
    size::Union{Nothing,Tuple{Vararg{Integer}}}=nothing,
)
    sz, g, vals, dom = _sampled_parts(grid, values, interpolation, domain, size)
    return _sampled(Val(sz), g, vals, interpolation, dom)
end

"""
    SampledTrajectory{size}(grid, values; interpolation, domain)

The same trajectory, with the size of its values given in the type, `()` for numbers or
`(n,)` for vectors of length `n`, so that the compiler knows it: the type of the result does
not depend on the data. An error when `values` has another size.
"""
function SampledTrajectory{N}(
    grid::AbstractVector{<:Real},
    values::AbstractArray{<:Number};
    interpolation::AbstractInterpolation=Linear(),
    domain::Union{Nothing,Tuple{Real,Real}}=nothing,
) where {N}
    _check_size(Val(N), "SampledTrajectory")
    _, g, vals, dom = _sampled_parts(grid, values, interpolation, domain, N)
    return _sampled(Val(N), g, vals, interpolation, dom)
end

# the parts are checked, and N is the size of a value
function _sampled(::Val{N}, g::Vector{T}, vals, interpolation::I, dom) where {N,T,I}
    return SampledTrajectory{N,I,T,typeof(vals)}(g, vals, interpolation, dom)
end

# the size of a value, the grid, the values and the domain of a sampled trajectory, checked
function _sampled_parts(grid, values, interpolation, domain, size)
    ctx = "SampledTrajectory"
    interpolation isa Union{Linear,PiecewiseConstant} || throw(
        IncorrectArgument(
            "the interpolation is not one of the package";
            got=string(typeof(interpolation)),
            expected="Linear() or PiecewiseConstant()",
            suggestion="write a trajectory type for another interpolation: a subtype of " *
                       "AbstractTrajectory with value_at, domain and with_domain",
            context=ctx,
        ),
    )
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
    vals = float.(Array(values))
    g = float.(collect(grid))
    T = eltype(g)
    if domain === nothing
        a, b = first(g), last(g)
    else
        a0, b0 = _check_domain(domain, ctx)
        # the domain takes the floating-point type of the grid; for another type of number
        # (a dual number), both take the common type
        if !(T <: AbstractFloat && typeof(a0) <: AbstractFloat)
            T = promote_type(T, typeof(a0))
            g = convert(Vector{T}, g)
        end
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
    return sz, g, vals, (a, b)
end

"""
$(TYPEDEF)

The components `rows` of a trajectory with vector values: a number when there is one
row. It shares the domain of its parent, and its grid and interpolation when the parent is
sampled.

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

The components `rows` of the trajectory `X`, whose values are vectors.
"""
function SelectedTrajectory(X::AbstractTrajectory, rows::AbstractVector{<:Integer})
    r = _selected_rows(X, rows)
    return SelectedTrajectory{vector_size(length(r)),typeof(X)}(X, r)
end

"""
    SelectedTrajectory{size}(X, rows)

The same trajectory, with the size of its values given in the type, `()` for one row or
`(n,)` for `n` rows, so that the compiler knows it. An error for another number of rows.
"""
function SelectedTrajectory{N}(
    X::AbstractTrajectory, rows::AbstractVector{<:Integer}
) where {N}
    _check_size(Val(N), "SelectedTrajectory")
    r = _selected_rows(X, rows)
    _same_size(Val(N), vector_size(length(r)), "SelectedTrajectory")
    return SelectedTrajectory{N,typeof(X)}(X, r)
end

function _selected_rows(X, rows)
    r = collect(Int, rows)
    sz = value_size(X)
    (length(sz) == 1 && !isempty(r) && all(i -> 1 ≤ i ≤ sz[1], r)) || throw(
        IncorrectArgument(
            "the rows are not components of the trajectory";
            got="[" * join(r, ", ") * "]",   # `juliac --trim=safe` refuses `string(r)`
            expected="indices of components, for a trajectory with vector values",
            context="SelectedTrajectory",
        ),
    )
    return r
end

"""
$(TYPEDEF)

The trajectory of another one whose values are real, with complex values. Internal: made by
`to_complex`.

$(TYPEDFIELDS)
"""
struct ComplexTrajectory{N,X<:AbstractTrajectory{N}} <: AbstractTrajectory{N}
    "the trajectory"
    parent::X
end

_complex(y::Number) = complex(y)
_complex(y::AbstractArray) = eltype(y) <: Complex ? y : complex.(y)

"""
    to_complex(X)

The trajectory `X` with complex values: the values of a sampled or constant trajectory are
converted, those of a function or of another trajectory when it is evaluated.
"""
to_complex(X::AbstractTrajectory) = ComplexTrajectory(X)
to_complex(X::ComplexTrajectory) = X
function to_complex(X::FunctionTrajectory{N}) where {N}
    f = _complex ∘ X.f
    return FunctionTrajectory{N,typeof(f),eltype(X.domain)}(f, X.domain)
end
function to_complex(X::ConstantTrajectory{N}) where {N}
    v = _complex(X.value)
    return ConstantTrajectory{N,typeof(v),eltype(X.domain)}(v, X.domain)
end
function to_complex(X::SampledTrajectory{N,I,T}) where {N,I,T}
    v = _complex(X.values)
    return SampledTrajectory{N,I,T,typeof(v)}(X.grid, v, X.interpolation, X.domain)
end

# ---------------------------------------------------------------------------------------
# Getters

"""
$(TYPEDSIGNATURES)

The domain `(a, b)` of a trajectory: it throws a `DomainError` at a time outside
`[a - δ, b + δ]`, where `δ = 8 eps(max(|a|, |b|, 1))` for finite ends.
"""
function domain(X::AbstractTrajectory)
    hasfield(typeof(X), :domain) || _missing_method(X, "domain(X)")
    return X.domain
end
domain(X::Union{SelectedTrajectory,ComplexTrajectory}) = domain(X.parent)

@noinline function _missing_method(X, method)
    T = nameof(typeof(X))
    throw(
        NotImplemented(
            "the trajectory type $T does not define $method";
            required_method="Trajectories.$method, for X::$T",
            suggestion="add this method (developer guide, Adding a trajectory type)",
            context="trajectory",
        ),
    )
end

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
with_domain(X::AbstractTrajectory, d) = _missing_method(X, "with_domain(X, d)")
function with_domain(X::ComplexTrajectory, d::Tuple{Real,Real})
    return ComplexTrajectory(with_domain(X.parent, d))
end
function with_domain(X::SelectedTrajectory{N}, d::Tuple{Real,Real}) where {N}
    P = with_domain(X.parent, d)
    return SelectedTrajectory{N,typeof(P)}(P, X.rows)
end
function with_domain(X::SampledTrajectory{N}, d::Tuple{Real,Real}) where {N}
    return SampledTrajectory{N}(X.grid, X.values; interpolation=X.interpolation, domain=d)
end

"""
$(TYPEDSIGNATURES)

The grid of a sampled trajectory, as stored, not to be changed; `nothing` for another
trajectory. Components of a trajectory (`SelectedTrajectory`) have the grid of their parent.
"""
time_grid(X::SampledTrajectory) = X.grid
time_grid(::AbstractTrajectory) = nothing
time_grid(X::Union{SelectedTrajectory,ComplexTrajectory}) = time_grid(X.parent)

"""
$(TYPEDSIGNATURES)

The interpolation of a sampled trajectory; `nothing` for another trajectory. Components of a
trajectory (`SelectedTrajectory`) have the interpolation of their parent.
"""
interpolation(X::SampledTrajectory) = X.interpolation
interpolation(::AbstractTrajectory) = nothing
interpolation(X::Union{SelectedTrajectory,ComplexTrajectory}) = interpolation(X.parent)

"""
$(TYPEDSIGNATURES)

The values of a sampled trajectory at the nodes of its grid, as stored; `nothing` for
another trajectory.
"""
Base.values(X::SampledTrajectory) = X.values
Base.values(::AbstractTrajectory) = nothing

# ---------------------------------------------------------------------------------------
# Evaluation

"""
    value_at(X, t)

The value of the trajectory `X` at a time `t` of its domain, checked before the call: a
number, or an array of the size of the values. A new trajectory type adds a method.
"""
value_at(X::AbstractTrajectory, t) = _missing_method(X, "value_at(X, t)")
value_at(X::ComplexTrajectory, t) = _complex(value_at(X.parent, t))
value_at(X::FunctionTrajectory, t) = X.f(t)
value_at(X::ConstantTrajectory{()}, t) = X.value
value_at(X::ConstantTrajectory, t) = copy(X.value)
function value_at(X::SampledTrajectory{()}, t)
    return _interp_scalar(X.interpolation, X.grid, X.values, t)
end
function value_at(X::SampledTrajectory, t)
    out = Array{_value_type(X, typeof(t))}(undef, value_size(X))
    value_at!(out, X, t)
    return out
end
# the element type of the values of a sampled trajectory at times of type T
function _value_type(X::SampledTrajectory, ::Type{T}) where {T}
    return _value_type(eltype(X.values), eltype(X.grid), float(T))
end
# two floating-point types: the precision of the values and of the time. Another type of
# number (a dual number) in the grid goes through the interpolation
function _value_type(X::SelectedTrajectory{N,<:SampledTrajectory}, ::Type{T}) where {N,T}
    return _value_type(X.parent, T)
end
_value_type(V, G, T) = G <: AbstractFloat ? promote_type(V, T) : promote_type(V, G, T)

value_at(X::SelectedTrajectory{()}, t) = _component(X.parent, X.rows[1], t)
value_at(X::SelectedTrajectory, t) = value_at(X.parent, t)[X.rows]
function value_at(X::SelectedTrajectory{N,<:SampledTrajectory}, t) where {N}
    out = Vector{_value_type(X.parent, typeof(t))}(undef, length(X.rows))
    value_at!(out, X, t)
    return out
end
# more specific than the two methods above, which are ambiguous for one row
function value_at(X::SelectedTrajectory{(),<:SampledTrajectory}, t)
    return _component(X.parent, X.rows[1], t)
end

# one component of a trajectory with vector values, without the vector when it is stored
_component(X::AbstractTrajectory, r, t) = value_at(X, t)[r]
_component(X::ConstantTrajectory, r, t) = X.value[r]
function _component(X::SampledTrajectory, r, t)
    L = length(X.values) ÷ length(X.grid)
    y = _interp_scalar(X.interpolation, X.grid, X.values, t, r, L)
    return convert(_value_type(X, typeof(t)), y)
end

"""
    value_at!(out, X, t)

The value of the trajectory `X`, whose values are arrays, at a time `t` of its domain, written
into `out`. By default, from `value_at`; a new trajectory type may add a method that does
not allocate.
"""
value_at!(out, X::AbstractTrajectory, t) = (out.=value_at(X, t); out)
value_at!(out, X::ConstantTrajectory, t) = (out.=X.value; out)
function value_at!(out, X::SampledTrajectory, t)
    L = length(X.values) ÷ length(X.grid)
    return _interp_value!(out, X.interpolation, X.grid, X.values, t, Base.OneTo(L), L)
end
value_at!(out, X::SelectedTrajectory, t) = _components!(out, X.parent, X.rows, t)

# some components of a trajectory with vector values, without a copy when they are stored
function _components!(out, X::AbstractTrajectory, rows, t)
    out .= view(value_at(X, t), rows)
    return out
end
_components!(out, X::ConstantTrajectory, rows, t) = (out.=view(X.value, rows); out)
function _components!(out, X::SampledTrajectory, rows, t)
    L = length(X.values) ÷ length(X.grid)
    return _interp_value!(out, X.interpolation, X.grid, X.values, t, rows, L)
end

# index of the interval [g[i], g[i+1]) that holds t, clamped to 1:K
function _bracket(g, t)
    i = searchsortedlast(g, t)
    return clamp(i, 1, length(g))
end

# the component r of a value of length L, stored at the node i
_node(v, i, r, L) = v[(i - 1) * L + r]

function _interp_scalar(::PiecewiseConstant, g, v, t, r=1, L=1)
    return _node(v, _bracket(g, t), r, L)
end
function _interp_scalar(::Linear, g, v, t, r=1, L=1)
    K = length(g)
    t ≤ g[1] && return _node(v, 1, r, L) + zero(t) * zero(v[1])
    t ≥ g[K] && return _node(v, K, r, L) + zero(t) * zero(v[K])
    i = _bracket(g, t)
    w = (t - g[i]) / (g[i + 1] - g[i])
    return _node(v, i, r, L) + w * (_node(v, i + 1, r, L) - _node(v, i, r, L))
end
# the components rows of the value at the node i, the part (i - 1) L + 1, …, i L of the values
function _node!(out, v, i, rows, L)
    o = (i - 1) * L
    @inbounds for (k, r) in enumerate(rows)
        out[k] = v[o + r]
    end
    return out
end
function _interp_value!(out, ::PiecewiseConstant, g, v, t, rows, L)
    return _node!(out, v, _bracket(g, t), rows, L)
end
function _interp_value!(out, ::Linear, g, v, t, rows, L)
    K = length(g)
    t ≤ g[1] && return _node!(out, v, 1, rows, L)
    t ≥ g[K] && return _node!(out, v, K, rows, L)
    i = _bracket(g, t)
    w = (t - g[i]) / (g[i + 1] - g[i])
    o = (i - 1) * L
    @inbounds for (k, r) in enumerate(rows)
        out[k] = v[o + r] + w * (v[o + L + r] - v[o + r])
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

"""
    covers(X, t)

Whether the time `t` is in the domain of the trajectory `X`, up to its tolerance.
"""
covers(X::AbstractTrajectory, t) = _inside(t, domain(X)...)

(X::AbstractTrajectory)(ts::AbstractVector{<:Real}) = _batched(X, ts)

# The values are computed first, then gathered in an array of their common type: a function
# may return values of different types (integers, then floats; real, then complex).
_batched(X::AbstractTrajectory, ts) = _gather([X(t) for t in ts], value_size(X))
# the type of the values of a sampled trajectory is known: they are written in place
_batched(X::SampledTrajectory{()}, ts) = _gather([X(t) for t in ts], ())
function _batched(X::SelectedTrajectory{(),<:SampledTrajectory}, ts)
    return _gather([X(t) for t in ts], ())
end
_batched(X::SampledTrajectory, ts) = _batched_in_place(X, ts)
function _batched(X::SelectedTrajectory{N,<:SampledTrajectory}, ts) where {N}
    return _batched_in_place(X, ts)
end
function _batched_in_place(X, ts)
    T = eltype(ts)
    isconcretetype(T) || return _gather([X(t) for t in ts], value_size(X))
    return X(Array{_value_type(X, T)}(undef, value_size(X)..., length(ts)), ts)
end

function _gather(ys::AbstractVector, ::Tuple{})
    isconcretetype(eltype(ys)) && return ys
    isempty(ys) && return Float64[]
    return convert(Vector{mapreduce(typeof, promote_type, ys)}, ys)
end
function _gather(ys::AbstractVector, sz::Tuple)
    out = Array{_common_eltype(ys)}(undef, sz..., length(ys))
    for (k, y) in enumerate(ys)
        view(out, ntuple(_ -> Colon(), Val(length(sz)))..., k) .= y
    end
    return out
end
function _common_eltype(ys)
    T = eltype(eltype(ys))
    isconcretetype(T) && return T
    return isempty(ys) ? Float64 : mapreduce(eltype, promote_type, ys)
end

# the value number k of batched values
@inline function _slice(out, ::AbstractTrajectory{N}, k) where {N}
    return view(out, ntuple(_ -> Colon(), Val(length(N)))..., k)
end

function (X::AbstractTrajectory{()})(out::AbstractVector, ts::AbstractVector{<:Real})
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
    N === () && throw(
        IncorrectArgument(
            "the values of the trajectory are numbers";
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
