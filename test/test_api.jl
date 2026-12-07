# One definition of the API: what a submodule exports is exported or public at top level.
# `TestKit` is the exception: its names are reached as `OCM.TestKit.name`.
# `Base.ispublic` exists from Julia 1.11 on: the test is skipped on 1.10.
@testset "public submodules expose no name the package does not" begin
    VERSION < v"1.11" && return @test_skip false
    for S in (
        Basics,
        Arguments,
        Times,
        OCM.Dynamics,
        OCM.Objective,
        OCM.PreModels,
        OCM.Constraints,
        OCM.Models,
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
    # Model, name, … are exported (D-A undone, dev-note 2026-12-06, P3)
    @test Base.isexported(OCM, :Model) && Base.isexported(OCM, :name)
    @test Base.ispublic(OCM, :box_argument)
end
