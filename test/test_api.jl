# One definition of the API: what a submodule exports is exported or public at top level.
@testset "public submodules expose no name the package does not" begin
    for S in (Basics, Arguments, Times, OCM.Dynamics, OCM.Objective, OCM.PreModels,
              OCM.Constraints, OCM.Models, OCM.Editing, OCM.Display)
        for s in names(S)
            s === nameof(S) && continue
            ok = Base.isexported(OCM, s) || (VERSION >= v"1.11" ? Base.ispublic(OCM, s) : true)
            ok || @info "not public at top level" S s
            @test ok
        end
    end
    @test !Base.isexported(OCM, :Model) && !Base.isexported(OCM, :name)
    if VERSION >= v"1.11"
        @test Base.ispublic(OCM, :Model) && Base.ispublic(OCM, :box_argument)
    end
end
