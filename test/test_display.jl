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

@testset "parts of a problem" begin
    pre = PreModel()
    variable!(pre, 1)
    time!(pre; t0=0, indf=1)
    state!(pre, 2)
    control!(pre, 1)
    time_point!(pre, "t1"; t=0.5)
    dynamics!(pre, 1, (r, t, x, u, v) -> (r[1] = x[2]))
    dynamics!(pre, 2, (r, t, x, u, v) -> (r[1] = u))
    objective!(pre, :max; mayer=(x0, xf, v) -> v, lagrange=(t, x, u, v) -> u^2)
    constraint!(pre, :path; f=(r, t, x, u, v) -> (r[1] = u), lb=0, label=:c)
    constraint!(pre, :state; rg=1:2, lb=[0, 0], label=:b)
    time_dependence!(pre; autonomous=true)
    ocp = build(pre)
    for (part, text) in (
        ocp.time => "TimeArgument(t)",
        state(ocp) => "StateArgument(x ∈ R², components x₁, x₂)",
        control(ocp) => "ControlArgument(u ∈ R)",
        times(ocp) => "TimeRegistry(t0 = 0.0, tf = free (index 1), t1 = 0.5)",
        OCM.initial_point(times(ocp)) => "FixedTime(t0 = 0.0)",
        OCM.final_point(times(ocp)) => "FreeTime(tf = free (index 1))",
        objective(ocp) => "ObjectiveFunction(maximise MayerTerm + LagrangeTerm)",
        OCM.terms(objective(ocp))[1] => "MayerTerm",
        OCM.FixedTime("t0", 0.1f0) => "FixedTime(t0 = 0.1)",
        OCM.FullDynamics(sin) => "FullDynamics",
        OCM.dynamics_declaration(ocp) => "PartialDynamics(rows 1, 2)",
        dynamics(ocp) => "Stacked(2 functions, rows 1, 2)",
        constraint_function(ocp, :c) => "constraint function (1 row)",
        constraint_function(ocp, :b) => "constraint function (components 1:2 of argument 2)",
    )
        @test sprint(show, part) == text
        @test sprint(show, MIME"text/plain"(), part) == text
    end
end

@testset "snapshots of the exact solutions" begin
    TK = OptimalControlModels.TestKit
    for p in TK.exact_solutions()
        file = joinpath(SNAPSHOTS, "solution_$p.txt")
        sol = TK.exact_solution(p)
        text = string(sprint(show, MIME"text/plain"(), sol), "\n\n", sprint(show, sol))
        UPDATE && write(file, text)
        @test isfile(file)
        isfile(file) && @test text == read(file, String)
    end
end

@testset "trajectories on one line" begin
    T = OptimalControlModels.Trajectories
    X = T.SampledTrajectory([0.0, 1.0, 2.0], [1.0 2.0 3.0; 4.0 5.0 6.0])
    @test repr(X) == "SampledTrajectory(2 values, 3 nodes on [0.0, 2.0])"
    @test repr(T.SelectedTrajectory(X, 1:1)) ==
        "SelectedTrajectory(number, 3 nodes on [0.0, 2.0])"
    @test repr(T.ConstantTrajectory(1.0)) == "ConstantTrajectory(number)"
    @test repr(T.FunctionTrajectory(t -> [t, t], 2)) == "FunctionTrajectory(2 values)"
    # the trajectories made complex
    @test T.to_complex(T.ConstantTrajectory(1.0))(0.5) === 1.0 + 0im
    Z = T.to_complex(T.SelectedTrajectory(X, 1:1))
    @test T.to_complex(Z) === Z && Z(1.0) === 2.0 + 0im
    @test repr(Z) == "ComplexTrajectory(number, 3 nodes on [0.0, 2.0])"
    @test repr(T.ConstantTrajectory(zeros(2, 3))) == "ConstantTrajectory(2 × 3 values)"
end
