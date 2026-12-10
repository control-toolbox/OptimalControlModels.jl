# Runs test files of CTParser.jl, unmodified, on the `@def` of OptimalControlModels, through
# a small layer of names and forms. Run by hand, see README.md.
module Replay
using Test, LinearAlgebra
using OptimalControlModels: OptimalControlModels
const O = OptimalControlModels

sc(a) = a isa AbstractVector && length(a) == 1 ? a[1] : a
macro def(args...)
    args = args[end] isa Bool ? args[1:(end - 1)] : args
    call = Expr(:macrocall, GlobalRef(O, Symbol("@def")), __source__, args[end])
    return esc(length(args) == 1 ? call : :($(args[1]) = $call))
end
dynamics(o) = (f=O.dynamics(o); (r, a...) -> f(r, map(sc, a)...))
wrapv(f) = isnothing(f) ? f : (a...) -> f(map(sc, a)...)
lagrange(o) = wrapv(O.lagrange(o))
mayer(o) = wrapv(O.mayer(o))
function constraint(o, l)
    k = O.kind_symbol(O.declaration_kind(O.constraint(o, l)))
    f = O.constraint_function(o, l)
    return (k, wrapv(f), O.constraint_bounds(o, l)...)
end
for f in names(O)
    f in
    (:dynamics, :lagrange, :mayer, :constraint, Symbol("@def"), :OptimalControlModels) ||
        (@eval const $f = getfield(O, $(QuoteNode(f))))
end

module CTBase
    using ..Replay: O
    const ParsingError = O.ParsingError
    const IncorrectArgument = O.IncorrectArgument
    const PreconditionError = O.PreconditionError
end
const CTModels = Replay
module CTParser
    using ..Replay: Replay
    const var"@def" = getfield(Replay, Symbol("@def"))
end
# the value of what a rejected statement assigns: every assertion on it fails
mutable struct Rejected end
for f in (:dynamics, :lagrange, :mayer)
    @eval $f(::Rejected) = error("the problem was rejected")
end
constraint(::Rejected, l) = error("the problem was rejected")
capture_stdout(f) = (
    try
        f()
    catch e
        e
    end,
    "",
)
# a statement of a testset that throws is recorded, and the next ones still run
assigned!(o, e) = o
function assigned!(o, e::Expr)
    if e.head === :(=) || e.head === :function
        l = e.args[1]
        while l isa Expr && l.head in (:call, :(::), :where)
            l = l.args[1]
        end
        l isa Symbol && push!(o, l)
        l isa Expr && l.head === :tuple && foreach(a -> a isa Symbol && push!(o, a), l.args)
    elseif e.head === :macrocall &&
        occursin("@def", string(e.args[1])) &&
        count(a -> !(a isa LineNumberNode), e.args) > 2
        e.args[3] isa Symbol && push!(o, e.args[3])
    end
    return o
end
robust(e) = e
function robust(e::Expr)
    if e.head === :macrocall &&
        e.args[1] === Symbol("@testset") &&
        e.args[end] isa Expr &&
        e.args[end].head === :block
        b = e.args[end]
        names = Set{Symbol}()
        foreach(a -> assigned!(names, a), b.args)
        line = Ref{Any}(nothing)
        out = Any[]
        isempty(names) || push!(out, Expr(:local, names...))
        for a in b.args
            if a isa LineNumberNode
                line[] = a
                push!(out, a)
                continue
            end
            if a isa Expr && a.head in (:struct, :using, :import, :const, :local)
                push!(out, a)
                continue
            end
            l = line[] === nothing ? 0 : line[].line
            # what a rejected statement assigns is reset: no test on the value before it
            reset = Any[:($n = Rejected()) for n in assigned!(Set{Symbol}(), a)]
            a = robust(a)
            push!(
                out,
                :(
                    try
                        ;$a;
                    catch err
                        ;println(
                            "STMT ERROR line ",
                            $l,
                            " :: ",
                            first(sprint(showerror, err), 400),
                        );
                        $(reset...)
                    end
                ),
            )
        end
        return Expr(:macrocall, e.args[1:(end - 1)]..., Expr(:block, out...))
    end
    return e
end
# evaluate the body of the functions test_*() statement by statement
function run(e)
    if e isa Expr && e.head === :toplevel || e isa Expr && e.head === :block
        foreach(run, e.args)
    elseif e isa Expr && e.head === :function && startswith(string(e.args[1]), "test_")
        run(e.args[2])
    elseif e isa Expr && e.head in (:using, :import)
    elseif e isa Expr && e.head === :module
        run(e.args[3])
    elseif !(e isa LineNumberNode)
        try
            Core.eval(Replay, robust(e))
        catch err
            println(
                "EVAL ERROR ",
                first(string(e), 80),
                " :: ",
                first(sprint(showerror, err), 300),
            )
        end
    end
end
end
@eval Main const CTParser = Replay.CTParser
using Test
@testset "replay" begin
    for f in ARGS
        @testset "$(basename(f))" begin
            Replay.run(Meta.parseall(read(f, String); filename=basename(f)))
        end
    end
end
