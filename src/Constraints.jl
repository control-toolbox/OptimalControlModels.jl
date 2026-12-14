"""
Constraints: the kind interface, the five kinds of the reference API (`:state`,
`:control`, `:variable` boxes; `:path`, `:boundary` nonlinear constraints), and the
merging of box constraints.

A kind is a type reached from its symbol by `constraint_kind(::Val{s})`. It implements
the kind interface (`kind_symbol`, `accepted_keywords`, `declare`, `declaration_keywords`,
`assemble`, `empty_block`, and optionally `requires`, `kind_issues`, `signature`;
`constraint_function` in `Models`, `show_math` in `Display`); its declaration type
implements `map_functions`. Core code never lists the kinds.
"""
module Constraints

using DocStringExtensions: TYPEDEF, TYPEDFIELDS, TYPEDSIGNATURES
using OrderedCollections: OrderedDict
using ..Basics
using ..Basics: Basics, dimension, map_functions
using ..Arguments
using ..Dynamics: Stacked
using ..PreModels

export AbstractConstraintKind, AbstractBoxKind, AbstractNonlinearKind
export StateBox, ControlBox, VariableBox, PathConstraint, BoundaryConstraint
export AbstractShape, PathShape, EndpointShape
export AbstractConstraintDeclaration, BoxDeclaration, NonlinearDeclaration
export AbstractConstraintBlock, BoxBlock, NonlinearBlock
export constraint_kind,
    kind_symbol,
    declare,
    requires,
    assemble,
    kind_issues,
    signature,
    multiplier_shape,
    empty_block,
    known_kinds,
    box_argument,
    constraint_range,
    accepted_keywords
export constraint!, declaration_kind, declaration_keywords, check_bounds, block_kind
export lower_bounds, upper_bounds, row_labels, rows, component_indices, block_function

# ---------------------------------------------------------------------------------------
# Kinds and shapes
# ---------------------------------------------------------------------------------------

"""
$(TYPEDEF)

Abstract type of the constraint kinds. A kind implements the kind interface:
`constraint_kind(::Val{s})`, `kind_symbol`, `accepted_keywords`, `declare`,
`declaration_keywords`, `assemble` and `empty_block`; `requires`, `kind_issues`,
`signature` (nonlinear kinds), `constraint_function` (in `Models`) and `show_math` (in
`Display`) have defaults or fallbacks.
"""
abstract type AbstractConstraintKind end

"Abstract type of the box kinds: bounds on components of one argument."
abstract type AbstractBoxKind <: AbstractConstraintKind end

"Abstract type of the nonlinear kinds: bounds on the value of a function."
abstract type AbstractNonlinearKind <: AbstractConstraintKind end

"Box constraints on the state, `:state`."
struct StateBox <: AbstractBoxKind end
"Box constraints on the control, `:control`."
struct ControlBox <: AbstractBoxKind end
"Box constraints on the variable, `:variable`."
struct VariableBox <: AbstractBoxKind end
"Nonlinear path constraints, `:path`, of path shape."
struct PathConstraint <: AbstractNonlinearKind end
"Nonlinear boundary constraints, `:boundary`, of endpoint shape."
struct BoundaryConstraint <: AbstractNonlinearKind end

"Abstract type of the callback shapes."
abstract type AbstractShape end
"Path shape `(t, x, u, v)`."
struct PathShape <: AbstractShape end
"Endpoint shape `(x0, xf, v)`."
struct EndpointShape <: AbstractShape end

"""
    constraint_kind(::Val{s})

The kind registered under the symbol `s`. A new kind adds a method.
"""
function constraint_kind end

constraint_kind(::Val{:state}) = StateBox()
constraint_kind(::Val{:control}) = ControlBox()
constraint_kind(::Val{:variable}) = VariableBox()
constraint_kind(::Val{:path}) = PathConstraint()
constraint_kind(::Val{:boundary}) = BoundaryConstraint()

"""
$(TYPEDSIGNATURES)

Symbols of the registered kinds, read from the methods of `constraint_kind`.
"""
function known_kinds()
    ks = Symbol[]
    for m in methods(constraint_kind)
        sig = Base.unwrap_unionall(m.sig)
        length(sig.parameters) == 2 || continue
        V = sig.parameters[2]
        V isa DataType && V <: Val && length(V.parameters) == 1 || continue
        s = V.parameters[1]
        s isa Symbol && push!(ks, s)
    end
    return sort!(ks)
end

"The kinds of the package, those of the quantum models last."
const KINDS = (:state, :control, :variable, :path, :boundary, :input, :static, :point)
# a constant text: the methods of `constraint_kind`, which give those of the extensions too
# (`known_kinds`), cannot be read in a compiled program
const KINDS_TEXT =
    "use :state, :control, :variable, :path or :boundary; the models of some domains also " *
    "have :input, :static or :point, and an extension can add others"

# Unknown symbols: the fallback throws (more specific methods win). Its parameter is a
# type variable, so `known_kinds` skips it. Dispatch keeps the check free for a constant
# symbol, where `hasmethod` cost a run-time call.
function constraint_kind(::Val{s}) where {s}
    return throw(
        IncorrectArgument(
            "unknown constraint kind :$s"; suggestion=KINDS_TEXT, context="constraint kind"
        ),
    )
end

constraint_kind(s::Symbol) = constraint_kind(Val(s))

# A method of the kind interface missing for a kind: an error that names it.
function _missing_method(f::Symbol, kind)
    return throw(
        NotImplemented(
            "the constraint kind $(typeof(kind)) has no method $f";
            required_method="$f, for the kind $(nameof(typeof(kind)))",
            suggestion="add a method of $f for $(typeof(kind)) (see the kind interface in the specification)",
            context="kind interface",
        ),
    )
end

"""
    kind_symbol(kind)

The symbol under which `kind` is registered.
"""
kind_symbol(kind::AbstractConstraintKind) = _missing_method(:kind_symbol, kind)
kind_symbol(::StateBox) = :state
kind_symbol(::ControlBox) = :control
kind_symbol(::VariableBox) = :variable
kind_symbol(::PathConstraint) = :path
kind_symbol(::BoundaryConstraint) = :boundary

"""
    requires(kind)

The parts of the pre-model (symbols of `is_declared`) that must be declared before a
constraint of this kind. Checked by `constraint!`, and again by `build` and `validate`.
Default: none.
"""
requires(::AbstractConstraintKind) = ()
requires(::StateBox) = (:state,)
requires(::ControlBox) = (:control,)
requires(::VariableBox) = (:variable,)

"""
    accepted_keywords(kind)

The keywords of `constraint!` (besides `label`) accepted by `kind`, as a tuple of
symbols. `constraint!` and `update_constraint!` reject any other keyword before calling
`declare`, so that `declare` only receives these.
"""
accepted_keywords(kind::AbstractConstraintKind) = _missing_method(:accepted_keywords, kind)
accepted_keywords(::AbstractBoxKind) = (:rg, :lb, :ub)
accepted_keywords(::AbstractNonlinearKind) = (:f, :lb, :ub, :codim_f)

function _check_keywords(kind, ks, context; label::Bool=true)
    acc = collect(Symbol, accepted_keywords(kind))::Vector{Symbol}
    bad = Symbol[k for k in ks if !(k in acc)]
    isempty(bad) || throw(
        IncorrectArgument(
            string(
                "keyword",
                length(bad) > 1 ? "s " : " ",
                join(string.(bad), ", "),
                " not accepted by a constraint of kind :",
                kind_symbol(kind),
            );
            suggestion=(label ? "use label or one of " : "use one of ") *
                       join(string.(acc), ", "),
            context=context,
        ),
    )
    return nothing
end

"""
    box_argument(kind)

The argument bounded by a box kind (`:state`, `:control`, `:variable`).
"""
function box_argument end
box_argument(::StateBox) = :state
box_argument(::ControlBox) = :control
box_argument(::VariableBox) = :variable

"""
    signature(kind)

The callback shape of a nonlinear kind: `PathShape()` or `EndpointShape()`.
"""
signature(kind::AbstractNonlinearKind) = _missing_method(:signature, kind)
signature(::PathConstraint) = PathShape()
signature(::BoundaryConstraint) = EndpointShape()

"""
    multiplier_shape(kind)

The shape of the multipliers of the kind in a solution: `PathShape()` (functions of the
time) or `EndpointShape()` (vectors). By default, the callback shape of a nonlinear kind;
the box kinds give theirs.
"""
multiplier_shape(kind::AbstractConstraintKind) = _missing_method(:multiplier_shape, kind)
multiplier_shape(kind::AbstractNonlinearKind) = signature(kind)
multiplier_shape(::StateBox) = PathShape()
multiplier_shape(::ControlBox) = PathShape()
multiplier_shape(::VariableBox) = EndpointShape()

# ---------------------------------------------------------------------------------------
# Declarations
# ---------------------------------------------------------------------------------------

"""
Abstract type of the declaration of one constraint. A declaration type implements
`map_functions` (a copy of the declaration when it holds no callback).
"""
abstract type AbstractConstraintDeclaration end

"""
$(TYPEDEF)

Declaration of a box constraint: bounds `lb ≤ a[rg] ≤ ub` on the argument `a` of the
kind. `rg` is `nothing` for the whole argument.

$(TYPEDFIELDS)
"""
struct BoxDeclaration{K<:AbstractBoxKind,R,T<:Real} <: AbstractConstraintDeclaration
    "kind"
    kind::K
    "components bounded (`nothing` for all)"
    rg::R
    "lower bounds"
    lb::Vector{T}
    "upper bounds"
    ub::Vector{T}
end

"""
$(TYPEDEF)

Declaration of a nonlinear constraint `lb ≤ f(…) ≤ ub`, `f` in place with the shape of
the kind.

$(TYPEDFIELDS)
"""
struct NonlinearDeclaration{K<:AbstractNonlinearKind,F,T<:Real} <:
       AbstractConstraintDeclaration
    "kind"
    kind::K
    "in-place function"
    f::F
    "lower bounds"
    lb::Vector{T}
    "upper bounds"
    ub::Vector{T}
end

Basics.dimension(d::AbstractConstraintDeclaration) = length(d.lb)
# not compiled again for each function
Basics.dimension(@nospecialize(d::NonlinearDeclaration)) = length(getfield(d, :lb))

Basics.map_functions(w, d::BoxDeclaration) = copy(d)
function Basics.map_functions(w, d::NonlinearDeclaration)
    return NonlinearDeclaration(d.kind, w(d.f), copy(d.lb), copy(d.ub))
end
function Basics.map_functions(w, d::AbstractConstraintDeclaration)
    return throw(
        NotImplemented(
            "map_functions has no method for the declaration $(typeof(d))";
            required_method="map_functions(w, d::$(nameof(typeof(d))))",
            suggestion="define map_functions(w, d::$(nameof(typeof(d)))), returning copy(d) if it holds no callback",
            context="map_functions",
        ),
    )
end

# Generic equality, hash and copy of declarations, field by field, so that a declaration
# type of an extension gets them right without writing them. Fields are compared with
# `isequal` (functions by identity, arrays elementwise, -0.0 and 0.0 differ), consistent
# with `hash`; two declarations of different type constructors are never equal.
_typename(d) = Base.typename(typeof(d))

function Base.:(==)(a::AbstractConstraintDeclaration, b::AbstractConstraintDeclaration)
    _typename(a) === _typename(b) || return false
    for i in 1:nfields(a)
        isequal(getfield(a, i), getfield(b, i)) || return false
    end
    return true
end

# the same, not compiled again for each function
function Base.:(==)(
    @nospecialize(a::NonlinearDeclaration), @nospecialize(b::NonlinearDeclaration)
)
    fa, fb = getfield(a, :f), getfield(b, :f)
    return isequal(getfield(a, :kind), getfield(b, :kind)) &&
           (fa === fb || isequal(fa, fb)) &&
           isequal(getfield(a, :lb), getfield(b, :lb)) &&
           isequal(getfield(a, :ub), getfield(b, :ub))
end

function Base.hash(d::AbstractConstraintDeclaration, h::UInt)
    h = hash(_typename(d).name, hash(:AbstractConstraintDeclaration, h))
    for i in 1:nfields(d)
        h = hash(getfield(d, i), h)
    end
    return h
end

_copy_field(x::AbstractArray) = copy(x)
_copy_field(x) = x

"""
    copy(d::AbstractConstraintDeclaration)

A copy of the declaration with its array fields copied (one level: other mutable fields
are shared), built with the default constructor `typeof(d)(fields...)`. A declaration
type whose constructor differs, or with nested mutable fields, adds a method of `copy`.
"""
function Base.copy(d::AbstractConstraintDeclaration)
    fs = Tuple(_copy_field(getfield(d, i)) for i in 1:nfields(d))
    hasmethod(typeof(d), typeof(fs)) || throw(
        NotImplemented(
            "the declaration type $(typeof(d)) has no default constructor, used by the generic copy";
            required_method="Base.copy(d::$(nameof(typeof(d))))",
            suggestion="add a method of Base.copy for $(typeof(d)) (see the kind interface in the specification)",
            context="kind interface",
        ),
    )
    return typeof(d)(fs...)
end

# the same for the built-in declarations, written out: the generic method is compiled
# again for each function, which takes about 0.1 s
function Base.copy(@nospecialize(d::NonlinearDeclaration))
    l, u = copy(getfield(d, :lb)), copy(getfield(d, :ub))
    return NonlinearDeclaration(getfield(d, :kind), getfield(d, :f), l, u)
end

"The keywords `kw`, with their types hidden: what takes them is compiled once."
function untyped(@nospecialize(kw::NamedTuple))
    ks = keys(kw)
    return NamedTuple{ks,NTuple{length(ks),Any}}(Tuple(kw))
end

"""
    declaration_keywords(d)

The keywords of `constraint!` that give back the declaration `d` with `declare`, as a
`NamedTuple`. `update_constraint!` merges new values into them.
"""
function declaration_keywords(d::AbstractConstraintDeclaration)
    return _missing_method(:declaration_keywords, declaration_kind(d))
end
"The keywords of `d` that an update keeps, when it gives the keywords `new`."
updated_keywords(d::AbstractConstraintDeclaration, new) = declaration_keywords(d)
declaration_keywords(d::BoxDeclaration) = (rg=d.rg, lb=d.lb, ub=d.ub)
declaration_keywords(d::NonlinearDeclaration) = (f=d.f, lb=d.lb, ub=d.ub)

"""
    declaration_kind(d)

The kind of the declaration `d`; by default its field `kind`. A declaration type of an
extension without this field adds a method.
"""
declaration_kind(d::AbstractConstraintDeclaration) = d.kind

# The element type of bound values: the declared one when concrete, else the promotion of
# the types of the values (so that `Real[1, big"0.1"]` keeps `BigFloat`).
function _valtype(v::AbstractVector)
    return if isconcretetype(eltype(v))
        eltype(v)
    else
        mapreduce(typeof, promote_type, v; init=Bool)
    end
end

function _vector(b, what, context)
    b isa Real && return [b]
    b isa AbstractVector{<:Real} && return collect(b)
    return throw(
        IncorrectArgument(
            "$what must be a real number or a vector of real numbers";
            got="a $(typeof(b))",
            suggestion="give $what as a real number or a vector of real numbers",
            context=context,
        ),
    )
end

# A label (or kind name) given as a symbol or a string; empty names are rejected.
function _label(x::Union{Symbol,AbstractString}, what="label")
    s = Symbol(x)
    s === Symbol("") && throw(
        IncorrectArgument(
            "empty $what";
            suggestion="give a nonempty symbol or string",
            context="constraint labels",
        ),
    )
    return s
end

"""
    check_bounds(lb, ub, context)

Check and normalise the bounds given to `constraint!`: at least one given (the other
infinite), numbers or vectors of the same length, no NaN, `lb ≤ ub`, no `lb = +Inf` nor
`ub = -Inf`, at least one finite bound; returns two vectors of floats, of the type of the
values (promoted). A helper for the `declare` method of a kind.
"""
function check_bounds(lb, ub, context)
    isnothing(lb) &&
        isnothing(ub) &&
        throw(
            IncorrectArgument(
                "no bound given"; suggestion="give lb, ub, or both", context=context
            ),
        )
    l = isnothing(lb) ? nothing : _vector(lb, "lb", context)
    u = isnothing(ub) ? nothing : _vector(ub, "ub", context)
    T = float(promote_type(_valtype(something(l, u)), _valtype(something(u, l))))
    l0, u0 = l, u
    l = isnothing(l) ? fill(T(-Inf), length(u)) : convert(Vector{T}, l)
    u = isnothing(u) ? fill(T(Inf), length(l)) : convert(Vector{T}, u)
    # a finite bound must stay finite in the common float type
    for (v0, v, nm) in ((l0, l, "lb"), (u0, u, "ub"))
        isnothing(v0) && continue
        i = findfirst(k -> isfinite(v0[k]) && !isfinite(v[k]), eachindex(v0))
        isnothing(i) || throw(
            IncorrectArgument(
                "$nm[$i] = $(v0[i]) overflows $T, the common type of the bounds";
                suggestion="give the bounds in a wider type",
                context=context,
            ),
        )
    end
    length(l) == length(u) || throw(
        IncorrectArgument(
            "lb has length $(length(l)) and ub length $(length(u))";
            got="lengths $(length(l)) and $(length(u))",
            expected="equal lengths",
            suggestion="give lb and ub with one entry per row",
            context=context,
        ),
    )
    isempty(l) && throw(
        IncorrectArgument(
            "empty bounds"; suggestion="give at least one bound", context=context
        ),
    )
    (any(isnan, l) || any(isnan, u)) && throw(
        IncorrectArgument(
            "NaN bound";
            suggestion="replace NaN by -Inf or Inf for a missing bound",
            context=context,
        ),
    )
    any(==(T(Inf)), l) && throw(
        IncorrectArgument(
            "lb = +Inf";
            suggestion="a lower bound +Inf admits no value",
            context=context,
        ),
    )
    any(==(T(-Inf)), u) && throw(
        IncorrectArgument(
            "ub = -Inf";
            suggestion="an upper bound -Inf admits no value",
            context=context,
        ),
    )
    all(isinf, l) &&
        all(isinf, u) &&
        throw(
            IncorrectArgument(
                "no finite bound";
                suggestion="give at least one finite bound",
                context=context,
            ),
        )
    bad = findall(l .> u)
    isempty(bad) || throw(
        IncorrectArgument(
            "lb > ub at rows [$(join(bad, ", "))]";
            suggestion="give lb ≤ ub componentwise",
            context=context,
        ),
    )
    return l, u
end

function checked_range(rg, n, context)
    r = rg isa Integer ? (Int(rg):Int(rg)) : rg
    r isa AbstractVector{<:Integer} || throw(
        IncorrectArgument(
            "rg must be an integer, a range or a vector of integers";
            got="a $(typeof(rg))",
            suggestion="give rg as an integer, a range or a vector of integers",
            context=context,
        ),
    )
    r isa OrdinalRange || (r = collect(Int, r))     # not shared with the caller
    isempty(r) && throw(
        IncorrectArgument(
            "empty range rg";
            suggestion="give at least one component in rg",
            context=context,
        ),
    )
    (minimum(r) ≥ 1 && maximum(r) ≤ n) || throw(
        IncorrectArgument(
            "range $r is outside 1:$n";
            got="$r",
            expected="components in 1:$n",
            suggestion="give components of the argument, in 1:$n",
            context=context,
        ),
    )
    allunique(r) || throw(
        IncorrectArgument(
            "range $r repeats a component";
            suggestion="give each component once in rg",
            context=context,
        ),
    )
    return r
end

"""
    constraint_range(d::BoxDeclaration, n)

Components bounded by a box declaration, for an argument of dimension `n`.
"""
constraint_range(d::BoxDeclaration, n::Integer) = isnothing(d.rg) ? (1:n) : d.rg

function _argument_dimension(pre::PreModel, what::Symbol)
    a = argument(pre, what)
    return isnothing(a) ? 0 : dimension(a)
end

"""
    declare(kind, pre; kw...)

Check and normalise the keywords of `constraint!` for `kind`, against the pre-model
`pre`, and return a declaration. Only the keywords of `accepted_keywords(kind)` are
passed (`constraint!` and `update_constraint!` reject the others).
"""
function declare(kind::AbstractConstraintKind, pre::PreModel; kw...)
    return _missing_method(:declare, kind)
end

"""
    box_refusal(a)

Why the argument `a` cannot have box constraints, as `(reason, suggestion)`, or `nothing`.
"""
box_refusal(a) = nothing

"""
    check_function(kind, f, pre, context)

Throws when `f` cannot be the function of a nonlinear constraint of this kind.
"""
check_function(kind, @nospecialize(f), pre, context) = nothing

function declare(kind::AbstractBoxKind, pre::PreModel; rg=nothing, lb=nothing, ub=nothing)
    ctx = "constraint!(pre, :$(kind_symbol(kind)))"
    refusal = box_refusal(argument(pre, box_argument(kind)))
    if !isnothing(refusal)
        reason, suggestion = refusal
        throw(IncorrectArgument(reason; suggestion, context=ctx))
    end
    n = _argument_dimension(pre, box_argument(kind))
    r = isnothing(rg) ? nothing : checked_range(rg, n, ctx)
    l, u = check_bounds(lb, ub, ctx)
    d = isnothing(r) ? n : length(r)
    length(l) == d || throw(
        IncorrectArgument(
            "bounds of length $(length(l)) for $d components";
            suggestion="give one bound per component of rg",
            context=ctx,
        ),
    )
    return BoxDeclaration(kind, r, l, u)
end

function declare(
    kind::AbstractNonlinearKind,
    pre::PreModel;
    f=nothing,
    lb=nothing,
    ub=nothing,
    codim_f=nothing,
)
    ctx = "constraint!(pre, :$(kind_symbol(kind)))"
    check_function(kind, f, pre, ctx)
    l, u = function_bounds(f, lb, ub, codim_f, ctx)
    return NonlinearDeclaration(kind, f, l, u)
end

# the bounds of the values of a function, checked with the function
function function_bounds(f, lb, ub, codim_f, ctx)
    isnothing(f) && throw(
        IncorrectArgument(
            "f is required";
            suggestion="give the function of the constraint with f=",
            context=ctx,
        ),
    )
    PreModels._check_callback(f, "f", ctx)
    l, u = check_bounds(lb, ub, ctx)
    if !isnothing(codim_f)
        codim_f == length(l) || throw(
            IncorrectArgument(
                "codim_f = $codim_f differs from the length $(length(l)) of the bounds";
                got="codim_f = $codim_f",
                expected="codim_f = $(length(l))",
                suggestion="give as many bounds as values of f, or omit codim_f",
                context=ctx,
            ),
        )
    end
    return l, u
end

# ---------------------------------------------------------------------------------------
# constraint!
# ---------------------------------------------------------------------------------------

"""
$(TYPEDSIGNATURES)

The default label of a new constraint of kind `s`: `Symbol(s, "_", k)` with the smallest
`k ≥ 1` not already used.
"""
function default_label(pre::PreModel, s::Symbol)
    k = 1
    while haskey(pre.constraints, Symbol(s, "_", k))
        k += 1
    end
    return Symbol(s, "_", k)
end

function _check_requires(pre::PreModel, kind, context)
    for w in requires(kind)
        is_declared(pre, w) || throw(
            PreconditionError(
                "$w must be declared before a constraint of kind :$(kind_symbol(kind))";
                suggestion="call $(w)! first",
                context=context,
            ),
        )
    end
    return nothing
end

"""
    constraint!(pre, kind; rg, f, lb, ub, label, codim_f)

Declare one constraint of kind `kind` (a `Symbol`: `:state`, `:control`, `:variable`,
`:path`, `:boundary`, or a kind added by an extension). See the specification for the
keywords of each kind. `label` is unique; by default `Symbol(kind, "_", k)`.
"""
function constraint!(
    pre::PreModel,
    kind_name::Union{Symbol,AbstractString};
    label::Union{Nothing,Symbol,AbstractString}=nothing,
    kw...,
)
    s = _label(kind_name, "kind")
    _constraint!(pre, s, isnothing(label) ? nothing : _label(label), untyped(values(kw)))
    return nothing
end

# returns the label
function _constraint!(
    pre::PreModel, s::Symbol, label::Union{Nothing,Symbol}, kw::NamedTuple
)
    kind = constraint_kind(s)
    ctx = "constraint!(pre, :$s)"
    kind_symbol(kind) === s || throw(
        IncorrectArgument(
            "the kind $(typeof(kind)) registered under :$s has the symbol :$(kind_symbol(kind))";
            suggestion="make constraint_kind(Val(s)) and kind_symbol agree (kind symbols are global names)",
            context=ctx,
        ),
    )
    _check_keywords(kind, keys(kw), ctx)
    _check_requires(pre, kind, ctx)
    lab = isnothing(label) ? default_label(pre, s) : label
    haskey(pre.constraints, lab) && throw(
        PreconditionError(
            "a constraint labelled :$lab is already declared";
            suggestion="choose another label, or use update_constraint! or remove_constraint!",
            context=ctx,
        ),
    )
    PreModels._store!(pre.constraints, lab, declare(kind, pre; kw...))
    isnothing(label) && push!(pre.default_labels, lab)
    return lab
end

# ---------------------------------------------------------------------------------------
# Blocks
# ---------------------------------------------------------------------------------------

"Abstract type of a block: the constraints of one kind, merged at build."
abstract type AbstractConstraintBlock end

"""
$(TYPEDEF)

Box constraints of one kind: rows `lb[i] ≤ a[indices[i]] ≤ ub[i]`, indices sorted and
distinct; `labels[i]` are the labels that declare row `i` (aliases after merging), and
`rows[label]` the rows of a label, in the order of its declaration (`rg`).

$(TYPEDFIELDS)
"""
struct BoxBlock{K<:AbstractBoxKind,T<:Real,R} <: AbstractConstraintBlock
    "kind"
    kind::K
    "components bounded, sorted"
    indices::Vector{Int}
    "lower bounds"
    lb::Vector{T}
    "upper bounds"
    ub::Vector{T}
    "labels of each row"
    labels::Vector{Vector{Symbol}}
    "rows of each label"
    rows::Dict{Symbol,Vector{Int}}
end

"""
$(TYPEDEF)

Nonlinear constraints of one kind, stacked: `f!(val, args...)` writes all rows,
`lb ≤ val ≤ ub`; `labels[i]` is the label of row `i`, and `rows[label]` the rows of a
label.

$(TYPEDFIELDS)
"""
struct NonlinearBlock{K<:AbstractNonlinearKind,F,T<:Real,R} <: AbstractConstraintBlock
    "kind"
    kind::K
    "stacked in-place function"
    f!::F
    "lower bounds"
    lb::Vector{T}
    "upper bounds"
    ub::Vector{T}
    "label of each row (one per row)"
    labels::Vector{Vector{Symbol}}
    "rows of each label"
    rows::Dict{Symbol,Vector{Int}}
end

# The number of rows `R` is in the type of a block, so that the size of its multipliers is
# known to the compiler. It is that of the bounds.
function BoxBlock(
    kind::K, indices, lb::Vector{T}, ub, labels, rows
) where {K<:AbstractBoxKind,T<:Real}
    return BoxBlock{K,T,length(lb)}(kind, indices, lb, ub, labels, rows)
end
function NonlinearBlock(
    kind::K, f!::F, lb::Vector{T}, ub, labels, rows
) where {K<:AbstractNonlinearKind,F,T<:Real}
    return NonlinearBlock{K,F,T,length(lb)}(kind, f!, lb, ub, labels, rows)
end

# Reading a block: the fields are internal. The defaults read the fields `lb`, `ub`,
# `labels` and `rows`, which a block of an extension either has or replaces by methods.

"""
    lower_bounds(block)

The lower bounds of the rows of a block (a vector, the block's own: do not mutate it).
"""
lower_bounds(b::AbstractConstraintBlock) = b.lb

"""
    upper_bounds(block)

The upper bounds of the rows of a block (a vector, the block's own: do not mutate it). A
row with `lower_bounds(b)[i] == upper_bounds(b)[i]` is an equality.
"""
upper_bounds(b::AbstractConstraintBlock) = b.ub

"""
    row_labels(block)

For each row of a block, the labels of the constraints that declare it (several when
box constraints were merged). The block's own vectors: do not mutate them.
"""
row_labels(b::AbstractConstraintBlock) = b.labels

"""
    rows(block, label)

The rows of a block declared by the constraint `label`, in declaration order. For a box
constraint this follows its range, so the rows may be unsorted (`rg = 3:-1:1` gives
`[3, 2, 1]`): do not take `first(r):last(r)` for them. The block's own vector: do not
mutate it.
"""
function rows(b::AbstractConstraintBlock, label::Symbol)
    r = b.rows
    haskey(r, label) || throw(
        PreconditionError(
            "no row of this block is labelled :$label";
            suggestion="see row_labels(block)",
            context="rows",
        ),
    )
    return r[label]
end

"""
    component_indices(block::BoxBlock)

The components bounded by the rows of a box block, sorted and distinct.
"""
component_indices(b::BoxBlock) = b.indices

"""
    block_function(block::NonlinearBlock)

The stacked in-place function of a nonlinear block: `f!(val, args...)` writes all rows,
with the arguments of the shape of the kind.
"""
block_function(b::NonlinearBlock) = b.f!

"""
    dimension(block)

Number of rows of a block: the length of `lower_bounds(block)`.
"""
Basics.dimension(b::AbstractConstraintBlock) = length(lower_bounds(b))
Basics.dimension(::BoxBlock{K,T,R}) where {K,T,R} = R
Basics.dimension(::NonlinearBlock{K,F,T,R}) where {K,F,T,R} = R

"""
    block_kind(block)

The kind of a block; by default its field `kind`. A block type of an extension without
this field adds a method.
"""
block_kind(b::AbstractConstraintBlock) = b.kind

"""
    empty_block(kind)

The block of a kind with no constraint, of dimension 0, returned by the getters of a
model without this kind.
"""
empty_block(kind::AbstractConstraintKind) = _missing_method(:empty_block, kind)
function empty_block(kind::AbstractBoxKind)
    return BoxBlock{typeof(kind),Float64,0}(
        kind, Int[], Float64[], Float64[], Vector{Symbol}[], Dict{Symbol,Vector{Int}}()
    )
end
function empty_block(kind::AbstractNonlinearKind)
    f! = Stacked((), ())
    return NonlinearBlock{typeof(kind),typeof(f!),Float64,0}(
        kind, f!, Float64[], Float64[], Vector{Symbol}[], Dict{Symbol,Vector{Int}}()
    )
end

function bounds_eltype(decls)
    return isempty(decls) ? Float64 : promote_type((eltype(last(d).lb) for d in decls)...)
end

"""
    assemble(kind, decls, pre)

Merge the declarations `decls` (a vector of `label => declaration` pairs, in declaration
order) of one kind into one immutable block. Called by `build` once `kind_issues` found
nothing.
"""
function assemble(kind::AbstractConstraintKind, decls, pre::PreModel)
    return _missing_method(:assemble, kind)
end

function assemble(kind::AbstractBoxKind, decls::AbstractVector{<:Pair}, pre::PreModel)
    T = bounds_eltype(decls)
    a = argument(pre, box_argument(kind))::AbstractArgument   # kind_issues checked it
    n = dimension(a)
    pos = Dict{Int,Int}()
    idx, lb, ub, labs = Int[], T[], T[], Vector{Symbol}[]
    for (label, d) in decls
        for (j, c) in enumerate(constraint_range(d, n))
            if haskey(pos, c)
                i = pos[c]
                lb[i] = max(lb[i], d.lb[j])
                ub[i] = min(ub[i], d.ub[j])
                push!(labs[i], label)
            else
                push!(idx, c)
                push!(lb, d.lb[j])
                push!(ub, d.ub[j])
                push!(labs, [label])
                pos[c] = length(idx)
            end
        end
    end
    p = sortperm(idx)
    idx, lb, ub, labs = idx[p], lb[p], ub[p], labs[p]
    # rows of each label in the order of its declaration (its range `rg`)
    row_of = Dict{Int,Int}(c => i for (i, c) in enumerate(idx))
    rows = Dict{Symbol,Vector{Int}}()
    for (label, d) in decls
        rows[label] = [row_of[c] for c in constraint_range(d, n)]
    end
    return BoxBlock(kind, idx, lb, ub, labs, rows)
end

function assemble(kind::AbstractNonlinearKind, decls::AbstractVector{<:Pair}, pre::PreModel)
    T = bounds_eltype(decls)
    lb, ub, labs = T[], T[], Vector{Symbol}[]
    ranges, fs = UnitRange{Int}[], Any[]
    rows = Dict{Symbol,Vector{Int}}()
    for (label, d) in decls
        k = length(lb)
        r = (k + 1):(k + dimension(d))
        push!(ranges, r)
        push!(fs, d.f)
        append!(lb, d.lb)
        append!(ub, d.ub)
        append!(labs, [[label] for _ in r])
        rows[label] = collect(r)
    end
    return NonlinearBlock(kind, Stacked(Tuple(ranges), Tuple(fs)), lb, ub, labs, rows)
end

"""
    kind_issues(kind, decls, pre)

Inconsistencies of the declarations `decls` of one kind with the pre-model `pre`, as a
vector of `Issue`: for the box kinds, ranges and bounds against the current dimensions,
empty merged boxes. Run by `build` and `validate` before `assemble`, only once the
requirements of the kind (`requires`) are met: core checks them for every kind. Default:
no issue.
"""
kind_issues(::AbstractConstraintKind, decls, pre::PreModel) = Issue[]

function _requires_issues(kind, decls, pre)
    issues = Issue[]
    for w in requires(kind)
        is_declared(pre, w) || push!(
            issues,
            Issue(
                "constraints $(join(":" .* string.(first.(decls)), ", ")) of kind :$(kind_symbol(kind)) need the $w, not declared";
                suggestion="declare the $w or remove these constraints",
                context="constraints",
            ),
        )
    end
    return issues
end

function kind_issues(kind::AbstractBoxKind, decls::AbstractVector{<:Pair}, pre::PreModel)
    issues = Issue[]
    refusal = box_refusal(argument(pre, box_argument(kind)))
    if !isnothing(refusal)
        ls = join(":" .* string.(first.(decls)), ", ")
        why, instead = refusal
        reason, suggestion = "box constraints $ls: $why", "remove them; $instead"
        return push!(issues, Issue(reason; suggestion, context="constraints"))
    end
    n = _argument_dimension(pre, box_argument(kind))
    T = bounds_eltype(decls)
    lo, hi, who = Dict{Int,T}(), Dict{Int,T}(), Dict{Int,Vector{Symbol}}()
    for (label, d) in decls
        r = constraint_range(d, n)
        if !isnothing(d.rg) && maximum(r) > n
            push!(
                issues,
                Issue(
                    "constraint :$label bounds components $r, outside 1:$n";
                    suggestion="update or remove the constraint",
                    context="constraints",
                ),
            )
            continue
        end
        if length(r) != dimension(d)
            push!(
                issues,
                Issue(
                    "constraint :$label has $(dimension(d)) bounds for $(length(r)) components";
                    suggestion="update or remove the constraint",
                    context="constraints",
                ),
            )
            continue
        end
        for (j, c) in enumerate(r)
            lo[c] = max(get(lo, c, T(-Inf)), d.lb[j])
            hi[c] = min(get(hi, c, T(Inf)), d.ub[j])
            push!(get!(who, c, Symbol[]), label)
        end
    end
    a = argument(pre, box_argument(kind))::AbstractArgument   # requirement checked above
    for c in sort!(collect(keys(lo)))
        lo[c] > hi[c] && push!(
            issues,
            Issue(
                "box constraints $(join(":" .* string.(who[c]), ", ")) on component $(components(a)[c]) of the $(box_argument(kind)) have an empty intersection [$(lo[c]), $(hi[c])]";
                suggestion="relax the bounds of the constraints on this component",
                context="constraints",
            ),
        )
    end
    return issues
end

# ---------------------------------------------------------------------------------------
# All kinds
# ---------------------------------------------------------------------------------------

# Declarations grouped by kind symbol, kinds in order of first declaration.
function _by_kind(pre::PreModel)
    groups = OrderedDict{Symbol,Tuple{Any,Vector{Pair{Symbol,Any}}}}()
    for (label, d) in pre.constraints
        k = declaration_kind(d)
        s = kind_symbol(k)
        g = get!(groups, s) do
            return (k, Pair{Symbol,Any}[])
        end
        push!(g[2], label => d)
    end
    return groups
end

# Declarations of one symbol made with two kind types: two packages register the symbol.
function _clash_issues(s, decls)
    ts = unique(Any[Base.typename(typeof(declaration_kind(d))).wrapper for (_, d) in decls])
    length(ts) > 1 || return Issue[]
    return [
        Issue(
            "constraints $(join(":" .* string.(first.(decls)), ", ")) of kind :$s were declared with different kind types $(join(string.(ts), ", "))";
            suggestion="two packages register the kind symbol :$s; load only one, or rename a kind",
            context="constraints",
        ),
    ]
end

"""
$(TYPEDSIGNATURES)

Inconsistencies of all the constraints of the pre-model: for each kind, its
requirements, then, once they are met, `kind_issues`.
"""
function constraints_issues(pre::PreModel)
    issues = Issue[]
    for (s, (kind, decls)) in _by_kind(pre)
        clash = _clash_issues(s, decls)
        isempty(clash) || (append!(issues, clash); continue)
        req = _requires_issues(kind, decls, pre)
        isempty(req) || (append!(issues, req); continue)
        append!(issues, kind_issues(kind, decls, pre))
    end
    return issues
end

"""
$(TYPEDSIGNATURES)

The `NamedTuple` of blocks of the pre-model, keyed by kind symbol, with only the kinds
present, in order of first declaration.
"""
function assemble_constraints(pre::PreModel)
    groups = _by_kind(pre)
    ks = Tuple(keys(groups))
    blocks = Tuple(assemble(kind, decls, pre) for (kind, decls) in values(groups))
    return NamedTuple{ks}(blocks)
end

end # module
