# Interior-point constraints, added to OptimalControlModels from outside the package,
# through the constraint-kind interface only: no file of the package is edited. This is
# the worked example of the developer guide (docs/src/developer.md).
#
#     lb ≤ h(x(τ), v) ≤ ub,  τ a time point of the registry (time_point!)
#
# The callback has a new shape, `h!(val, xτ, v)`.
module InteriorPointConstraints

using OptimalControlModels
using OptimalControlModels: Constraints, Display, Times, Basics, Issue
using OptimalControlModels.Constraints: declare
using OptimalControlModels.Display: DisplayNames, argument_name
using OptimalControlModels.Constraints:
    AbstractConstraintKind,
    AbstractShape,
    AbstractConstraintDeclaration,
    AbstractConstraintBlock

export InteriorPoint, InteriorShape, InteriorDeclaration, InteriorBlock

# 1. The kind, its symbol and its callback shape.
struct InteriorPoint <: AbstractConstraintKind end
struct InteriorShape <: AbstractShape end         # (xτ, v)

Constraints.constraint_kind(::Val{:interior}) = InteriorPoint()
Constraints.kind_symbol(::InteriorPoint) = :interior
# checked by constraint!, build, validate
Constraints.requires(::InteriorPoint) = (:time, :state)
# others rejected by core
Constraints.accepted_keywords(::InteriorPoint) = (:time, :f, :lb, :ub)
Constraints.signature(::InteriorPoint) = InteriorShape()
# in a solution, its multipliers are vectors, as for the boundary constraints
Constraints.multiplier_shape(::InteriorPoint) = Constraints.EndpointShape()

# 2. The declaration: a time point, a function and bounds. `==`, `hash` and `copy` are
# generic (field by field), and `declaration_kind` reads the field `kind`.
struct InteriorDeclaration{F,T<:Real} <: AbstractConstraintDeclaration
    kind::InteriorPoint
    time::String
    f::F
    lb::Vector{T}
    ub::Vector{T}
end

function Constraints.declare(
    kind::InteriorPoint, pre::PreModel; time=nothing, f=nothing, lb=nothing, ub=nothing
)
    ctx = "constraint!(pre, :interior)"
    isnothing(time) &&
        throw(IncorrectArgument("time (the name of a time point) is required"; context=ctx))
    isnothing(f) && throw(IncorrectArgument("f is required"; context=ctx))
    # bounds are normalised as for the built-in kinds (a developer helper of OCM)
    l, u = Constraints.check_bounds(lb, ub, ctx)
    return InteriorDeclaration(kind, string(time), f, l, u)
end

function Constraints.declaration_keywords(d::InteriorDeclaration)
    return (time=d.time, f=d.f, lb=d.lb, ub=d.ub)
end

# The callback, for transformations of all the callbacks of a problem (map_functions).
function OptimalControlModels.map_functions(w, d::InteriorDeclaration)
    return InteriorDeclaration(d.kind, d.time, w(d.f), copy(d.lb), copy(d.ub))
end

# 3. Consistency at build: the time point must exist (the requirements are checked by
# core before).
function Constraints.kind_issues(
    kind::InteriorPoint, decls::AbstractVector{<:Pair}, pre::PreModel
)
    issues = Issue[]
    reg = times(pre)
    names = if isnothing(reg)
        String[]
    else
        [
            Basics.name(p) for p in (
                Times.initial_point(reg),
                Times.final_point(reg),
                Times.interior_points(reg)...,
            )
        ]
    end
    for (label, d) in decls
        d.time in names || push!(
            issues,
            Issue(
                "constraint :$label refers to the time point \"$(d.time)\", not declared";
                suggestion="declare it with time_point!",
                context="interior constraints",
            ),
        )
    end
    return issues
end

# 4. The block: rows of all declarations and, for each label, its rows, its time point
# and its function (each label is evaluated at its own time point, so the functions are
# not stacked into one).
struct InteriorBlock{T<:Real} <: AbstractConstraintBlock
    kind::InteriorPoint
    lb::Vector{T}
    ub::Vector{T}
    labels::Vector{Vector{Symbol}}
    rows::Dict{Symbol,Vector{Int}}
    times::Dict{Symbol,String}              # label => time point
    functions::Dict{Symbol,Any}             # label => h!(val, xτ, v)
end

function Constraints.assemble(
    kind::InteriorPoint, decls::AbstractVector{<:Pair}, pre::PreModel
)
    T = isempty(decls) ? Float64 : promote_type((eltype(last(d).lb) for d in decls)...)
    lb, ub, labs = T[], T[], Vector{Symbol}[]
    rows, times, fs = Dict{Symbol,Vector{Int}}(), Dict{Symbol,String}(), Dict{Symbol,Any}()
    for (label, d) in decls
        r = (length(lb) + 1):(length(lb) + length(d.lb))
        append!(lb, d.lb)
        append!(ub, d.ub)
        append!(labs, [[label] for _ in r])
        rows[label] = collect(r)
        times[label] = d.time
        fs[label] = d.f
    end
    return InteriorBlock(kind, lb, ub, labs, rows, times, fs)
end

function Constraints.empty_block(kind::InteriorPoint)
    return InteriorBlock(
        kind,
        Float64[],
        Float64[],
        Vector{Symbol}[],
        Dict{Symbol,Vector{Int}}(),
        Dict{Symbol,String}(),
        Dict{Symbol,Any}(),
    )
end

# 5. Display, with the names of the problem.
function Display.show_math(io::IO, ::InteriorPoint, block::InteriorBlock, nm::DisplayNames)
    x, v = argument_name(nm, :state), argument_name(nm, :variable)
    for l in sort!(collect(keys(block.rows)); by=l -> first(block.rows[l]))
        r = block.rows[l]
        print(
            io,
            "\n      :",
            l,
            "  ",
            block.lb[r],
            " ≤ h(",
            x,
            "(",
            block.times[l],
            "), ",
            v,
            ") ≤ ",
            block.ub[r],
        )
    end
    return nothing
end

end # module
