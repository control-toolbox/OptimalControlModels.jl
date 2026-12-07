# The problems of OptimalControlProblems.jl written with `@def`, parsed and evaluated by
# OptimalControlModels, without that package. Run by hand, see README.md.
module Coll
using OptimalControlModels, Random, LinearAlgebra
const R = joinpath(ARGS[1], "ext")
module OptimalControlProblems
    module Catalogue
        _warn_if_draft(a...) = nothing
    end
    module Metadata
        _initial_guess(a...) = nothing
    end
    module Problems
        _problem(name, b, ocp, init, params) = ocp
    end
end
struct OptimalControlBackend end
struct OptimalControlScalarizedBackend end
const OrderedDict = Dict
const META = Dict{Symbol,Any}()
parameters_data(p, q) = META[p][:parameters]
probs = [Symbol(splitext(f)[1]) for f in readdir(joinpath(R, "OptimalControlModels"))]
function inc(f)
    try
        Base.include(Coll, f)
        true
    catch e
        println("LOAD ", basename(f), ": ", first(sprint(showerror, e), 500))
        false
    end
end
for p in probs
    Core.eval(OptimalControlProblems, :(function $p end))
    inc(joinpath(R, "MetaData", "$p.jl")) &&
        (META[p] = Base.invokelatest(getglobal, Coll, Symbol(p, "_meta")))
    inc(joinpath(R, "OptimalControlModels", "$p.jl"))
    g = joinpath(R, "OptimalControlScalarizedModels", "$p.jl")
    isfile(g) && inc(g)
end
pt(n) =
    if n == 0
        nothing
    elseif n == 1
        0.3 + 0.1rand()
    else
        0.3 .+ 0.1rand(n)
    end
function vals(o, P)
    t, x, u, v, x0, xf = P
    r = zeros(state_dimension(o))
    dynamics(o)(r, t, x, u, v)
    d = Any[:dynamics => r]
    has_mayer_cost(o) && push!(d, :mayer => mayer(o)(x0, xf, v))
    has_lagrange_cost(o) && push!(d, :lagrange => lagrange(o)(t, x, u, v))
    rows = Dict{Symbol,Vector{Any}}()
    for l in constraint_labels(o)
        c = constraint_function(o, l)
        k = OptimalControlModels.kind_symbol(
            OptimalControlModels.declaration_kind(constraint(o, l))
        )
        append!(
            get!(rows, k, Any[]),
            zip(
                vcat(k in (:boundary, :variable) ? c(x0, xf, v) : c(t, x, u, v)),
                constraint_bounds(o, l)...,
            ),
        )
    end
    for (k, r) in rows
        push!(d, k => collect(Iterators.flatten(r)))
    end
    return d
end
function main()
    ok = cmp = 0
    for p in probs
        f = getfield(OptimalControlProblems, p)
        Random.seed!(1)
        ms = Any[]
        for B in (OptimalControlBackend, OptimalControlScalarizedBackend)
            hasmethod(f, Tuple{B}) || continue
            try
                o = f(B())
                P = (
                    0.5,
                    pt(state_dimension(o)),
                    pt(control_dimension(o)),
                    pt(variable_dimension(o)),
                    pt(state_dimension(o)),
                    pt(state_dimension(o)),
                )
                isempty(ms) || (P = ms[1][2])
                push!(ms, (vals(o, P), P, o))
                ok += 1
            catch e
                println("FAIL ", p, " ", nameof(B), ": ", first(sprint(showerror, e), 900))
            end
        end
        if length(ms) == 2
            a, b = Dict(ms[1][1]), Dict(ms[2][1])
            same =
                keys(a) == keys(b) && all(
                    length(a[k]) == length(b[k]) && all(isapprox.(a[k], b[k]; rtol=1e-10))
                    for k in keys(a)
                )
            cmp += same
            same || println(
                "DIFF ",
                p,
                " ",
                [
                    k => (get(a, k, 0), get(b, k, 0)) for
                    k in union(keys(a), keys(b)) if get(a, k, 0) != get(b, k, 0)
                ],
            )
        end
        println(rpad(p, 28), length(ms), " version(s)", length(ms) == 2 ? " compared" : "")
    end
    return println("evaluated ", ok, "; equal to the scalarised version ", cmp)
end
end
Base.invokelatest(Coll.main)
