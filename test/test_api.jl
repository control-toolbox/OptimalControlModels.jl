# One definition of the API: what a submodule exports is exported or public at top level.
# `TestKit` is the exception: its names are reached as `OCM.TestKit.name`.
# `Base.ispublic` exists from Julia 1.11 on: the test is skipped on 1.10.
@testset "public submodules expose no name the package does not" begin
    VERSION < v"1.11" && return @test_skip false
    for S in (
        Basics,
        Arguments,
        Times,
        OCM.Trajectories,
        OCM.Dynamics,
        OCM.Objective,
        OCM.PreModels,
        OCM.Constraints,
        OCM.Models,
        OCM.Solutions,
        OCM.Editing,
        OCM.Display,
        OCM.Abstract,
    )
        for s in names(S)
            s === nameof(S) && continue
            ok = Base.isexported(OCM, s) || Base.ispublic(OCM, s)
            ok || @info "not public at top level" S s
            @test ok
        end
    end
    Q = OCM.Quantum
    for S in (
        Q.Operators,
        Q.Schrodinger,
        Q.Functionals,
        Q.QuantumSetters,
        Q.QuantumConstraints,
        Q.QuantumModels,
    )
        for s in names(S)
            s === nameof(S) && continue
            ok = Base.isexported(Q, s) || Base.ispublic(Q, s)
            ok || @info "not public in Quantum" S s
            @test ok
        end
    end
    # the names of the submodule are its own
    @test isempty(setdiff(intersect(names(Q), names(OCM)), (:Quantum,)))
    # Model, name, … are exported
    @test Base.isexported(OCM, :Model) && Base.isexported(OCM, :name)
    @test Base.ispublic(OCM, :box_argument)
end

# The submodule adds methods to the functions of the package, which does not know it.
@testset "the core does not name the submodule" begin
    src = joinpath(dirname(@__DIR__), "src")
    for f in filter(endswith(".jl"), readdir(src))
        f == "OptimalControlModels.jl" && continue
        @test !occursin(
            r"quantum|hamiltonian|schr[oö]dinger"i, read(joinpath(src, f), String)
        )
    end
end

# The internal functions of the core to which the submodule adds methods, so that a new one is a
# visible change. To update the list, write `hooks(OCM.Quantum)` in the file, one name per line.
_inside(M, Q) = M === Q || (parentmodule(M) !== M && _inside(parentmodule(M), Q))
function hooks(Q)
    out = String[]
    for s in names(OCM; all=true)
        M = isdefined(OCM, s) ? getfield(OCM, s) : nothing
        (M isa Module && M ∉ (OCM, Q) && parentmodule(M) === OCM) || continue
        for x in names(M; all=true)
            (startswith(string(x), "#") || !isdefined(M, x)) && continue
            f = getfield(M, x)
            (f isa Function && parentmodule(f) === M) || continue
            (Base.ispublic(M, x) || Base.ispublic(OCM, x)) && continue
            any(m -> _inside(m.module, Q), methods(f)) && push!(out, "$s.$x")
        end
    end
    return sort!(out)
end
@testset "internal functions extended by the submodule" begin
    VERSION < v"1.11" && return @test_skip false
    @test hooks(OCM.Quantum) ==
        readlines(joinpath(@__DIR__, "snapshots", "quantum_hooks.txt"))
end
