using OptimalControlModels.TestKit: problem, problems

# Snapshot tests: the text display of every test problem (model and pre-model) is
# compared with test/snapshots/<name>.txt. To regenerate after an intended change:
#   OCM_UPDATE_SNAPSHOTS=true julia --project -e 'using Pkg; Pkg.test()'
const SNAPSHOTS = joinpath(@__DIR__, "snapshots")
const UPDATE = get(ENV, "OCM_UPDATE_SNAPSHOTS", "false") == "true"

function snapshot(name)
    tp = problem(name)
    pretext = sprint(show, MIME"text/plain"(), tp.pre)
    ocp = with_logger(NullLogger()) do
        return build(tp.pre)
    end
    return string(
        sprint(show, MIME"text/plain"(), ocp),
        "\n\n",
        sprint(show, ocp),
        "\n\n",
        pretext,
        "\n\n",
        sprint(show, tp.pre),
        "\n",
    )
end

@testset "snapshots" begin
    for p in problems()
        file = joinpath(SNAPSHOTS, "$p.txt")
        text = snapshot(p)
        UPDATE && write(file, text)
        @test isfile(file)
        isfile(file) && @test text == read(file, String)
    end
end

@testset "incomplete pre-model" begin
    pre = PreModel()
    @test sprint(show, MIME"text/plain"(), pre) ==
        "Pre-model of an optimal control problem (time dependence not declared)\n" *
          "  missing for build: time!, state!, dynamics!, objective!, time_dependence!"
    state!(pre, 2)
    constraint!(pre, :state; rg=1, lb=0)
    text = sprint(show, MIME"text/plain"(), pre)
    @test occursin(":state_1  state, components 1:1, 0.0 ≤ ·", text)
    @test sprint(show, pre) == "PreModel(1 constraint)"
end

@testset "show_math without names" begin
    pre = PreModel()
    state!(pre, 2)
    constraint!(pre, :state; rg=2, lb=0, ub=1)
    blk = OptimalControlModels.Constraints.assemble_constraints(pre).state
    text = sprint(OptimalControlModels.Display.show_math, blk.kind, blk)
    @test occursin("0.0 ≤ x₂(t) ≤ 1.0", text)   # default component names
end
