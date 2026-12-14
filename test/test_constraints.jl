using OptimalControlModels.Constraints:
    StateBox,
    ControlBox,
    VariableBox,
    PathConstraint,
    BoundaryConstraint,
    PathShape,
    EndpointShape,
    BoxDeclaration,
    NonlinearDeclaration,
    BoxBlock,
    NonlinearBlock,
    constraint_kind,
    kind_symbol,
    requires,
    signature,
    known_kinds,
    empty_block,
    default_label,
    assemble_constraints,
    constraints_issues,
    constraint_range
using OptimalControlModels.PreModels: PreModel

function base_pre(; n=2, m=1, q=0)
    pre = PreModel()
    state!(pre, n)
    m > 0 && control!(pre, m)
    q > 0 && variable!(pre, q)
    return pre
end

c!(val, t, x, u, v) = (val[1]=x[1] + u; nothing)
c2!(val, t, x, u, v) = (val[1]=x[2]; val[2]=u^2; nothing)
b!(val, x0, xf, v) = (val[1]=x0[1]; val[2]=xf[1]; nothing)

@testset "kinds" begin
    @test constraint_kind(:state) === StateBox()
    @test constraint_kind(:control) === ControlBox()
    @test constraint_kind(:variable) === VariableBox()
    @test constraint_kind(:path) === PathConstraint()
    @test constraint_kind(:boundary) === BoundaryConstraint()
    # the five kinds of v0.1 (kinds of the test extensions may be loaded too)
    @test [:boundary, :control, :path, :state, :variable] ⊆ known_kinds()
    # the constant text names the kinds of the package, and they are all registered
    @test OptimalControlModels.Constraints.KINDS ⊆ known_kinds()
    @test all(OptimalControlModels.Constraints.KINDS) do k
        return occursin(":$k", OptimalControlModels.Constraints.KINDS_TEXT)
    end
    err = try
        constraint_kind(:mixed)
    catch e
        e
    end
    @test err isa IncorrectArgument
    @test occursin(":path", err.suggestion)
    for s in (:boundary, :control, :path, :state, :variable)
        @test kind_symbol(constraint_kind(s)) == s
    end
    @test requires(StateBox()) == (:state,)
    @test requires(ControlBox()) == (:control,)
    @test requires(VariableBox()) == (:variable,)
    @test requires(PathConstraint()) == ()
    @test signature(PathConstraint()) === PathShape()
    @test signature(BoundaryConstraint()) === EndpointShape()
end

@testset "box: declaration" begin
    pre = base_pre(; n=3, m=2, q=1)
    constraint!(pre, :state; lb=[0, 0, 0], ub=[1, 2, 3])
    d = constraint(pre, :state_1)
    @test d isa BoxDeclaration
    @test d.rg === nothing && constraint_range(d, 3) == 1:3
    @test d.lb == [0.0, 0.0, 0.0] && eltype(d.lb) == Float64
    constraint!(pre, :state; rg=2, ub=5, label=:x2)
    d = constraint(pre, :x2)
    @test d.rg == 2:2 && d.lb == [-Inf] && d.ub == [5.0]
    constraint!(pre, :control; rg=1:2:1, lb=-1)
    @test constraint(pre, :control_1).rg == 1:2:1
    constraint!(pre, :variable; lb=0)
    @test constraint(pre, :variable_1).lb == [0.0]
    # equality
    constraint!(pre, :control; rg=2, lb=1, ub=1, label=:ueq)
    @test constraint(pre, :ueq).lb == constraint(pre, :ueq).ub
    # errors
    @test_throws IncorrectArgument constraint!(pre, :state; rg=1:2, lb=0)          # 1 bound, 2 comps
    @test_throws IncorrectArgument constraint!(pre, :state; rg=4, lb=0)            # outside
    @test_throws IncorrectArgument constraint!(pre, :state; rg=2:1, lb=0)          # empty
    @test_throws IncorrectArgument constraint!(pre, :state; rg=[1, 1], lb=[0, 0])  # repeated
    @test_throws IncorrectArgument constraint!(pre, :state; rg=1)                  # no bound
    @test_throws IncorrectArgument constraint!(pre, :state; rg=1, lb=2, ub=1)      # lb > ub
    @test_throws IncorrectArgument constraint!(pre, :state; rg=1, lb=NaN)
    @test_throws IncorrectArgument constraint!(pre, :state; rg=1:2, lb=[0], ub=[1, 2])
    @test_throws IncorrectArgument constraint!(pre, :state; rg=1, lb=0, f=c!)
    @test_throws IncorrectArgument constraint!(pre, :state; rg=1, lb=0, codim_f=1)
    @test_throws IncorrectArgument constraint!(pre, :state; rg=1, lb="a")
    # what was received and what was expected
    e = try
        constraint!(pre, :state; rg=4, lb=0)
    catch e
        e
    end
    @test (e.got, e.expected) == ("4:4", "components in 1:3")
    @test contains(sprint(showerror, e), r"Got +4:4")
    e = try
        constraint!(pre, :state; rg=1:2, lb=[0], ub=[1, 2])
    catch e
        e
    end
    @test (e.got, e.expected) == ("lengths 1 and 2", "equal lengths")
    # requirements
    @test_throws PreconditionError constraint!(base_pre(; m=0), :control; lb=0)
    @test_throws PreconditionError constraint!(base_pre(), :variable; lb=0)
    @test_throws PreconditionError constraint!(PreModel(), :state; lb=0)
end

@testset "nonlinear: declaration" begin
    pre = base_pre()
    constraint!(pre, :path; f=c!, lb=0, ub=1)
    d = constraint(pre, :path_1)
    @test d isa NonlinearDeclaration && d.f === c! && dimension(d) == 1
    constraint!(pre, :boundary; f=b!, lb=[0, 1], ub=[0, 1], codim_f=2, label=:ends)
    @test dimension(constraint(pre, :ends)) == 2
    constraint!(pre, :path; f=c2!, ub=[1, 2])
    @test constraint(pre, :path_2).lb == [-Inf, -Inf]
    @test_throws IncorrectArgument constraint!(pre, :path; lb=0)                       # no f
    @test_throws IncorrectArgument constraint!(pre, :path; f=c!, rg=1, lb=0)          # rg
    @test_throws IncorrectArgument constraint!(pre, :path; f=c!, lb=0, codim_f=2)     # codim
    @test_throws IncorrectArgument constraint!(pre, :boundary; f=b!)                  # no bound
    # no requirement: a nonlinear constraint can come first
    pre = PreModel()
    constraint!(pre, :path; f=c!, lb=0)
    @test (:path_1 in constraint_labels(pre))
end

@testset "labels" begin
    pre = base_pre()
    @test default_label(pre, :state) == :state_1
    constraint!(pre, :state; lb=[0, 0])
    constraint!(pre, :state; rg=1, lb=0, label=:state_2)
    constraint!(pre, :state; rg=2, lb=0)
    @test constraint_labels(pre) == [:state_1, :state_2, :state_3]
    @test_throws PreconditionError constraint!(pre, :path; f=c!, lb=0, label=:state_1)
    remove_constraint!(pre, :state_1)
    @test default_label(pre, :state) == :state_1
    @test_throws IncorrectArgument constraint!(pre, :mixed; lb=0)
end

@testset "box: assembly and merging" begin
    pre = base_pre(; n=3)
    constraint!(pre, :state; rg=3, lb=0, ub=10, label=:a)
    constraint!(pre, :state; rg=1:2, lb=[-1, -2], ub=[1, 2], label=:b)
    constraint!(pre, :state; rg=3, lb=2, ub=20, label=:c)
    @test isempty(constraints_issues(pre))
    cs = @test_logs min_level = Logging.Warn assemble_constraints(pre)   # build warns, not assemble
    @test keys(cs) == (:state,)
    blk = cs.state
    @test blk isa BoxBlock
    @test blk.indices == [1, 2, 3]
    @test blk.lb == [-1.0, -2.0, 2.0]
    @test blk.ub == [1.0, 2.0, 10.0]
    @test blk.labels == [[:b], [:b], [:a, :c]]
    @test blk.rows[:a] == [3] && blk.rows[:c] == [3] && blk.rows[:b] == [1, 2]
    @test dimension(blk) == 3
    # empty intersection
    constraint!(pre, :state; rg=3, ub=1, label=:d)
    issues = constraints_issues(pre)
    @test length(issues) == 1
    @test occursin("empty intersection", issues[1].msg)
    # equality inside a box: fine
    pre = base_pre(; n=1)
    constraint!(pre, :state; lb=0, ub=1)
    constraint!(pre, :state; lb=1, ub=1)
    @test isempty(constraints_issues(pre))
    blk = assemble_constraints(pre).state
    @test blk.lb == blk.ub == [1.0]
end

@testset "box: issues after a change of dimension" begin
    pre = base_pre(; n=3)
    constraint!(pre, :state; rg=3, lb=0, label=:x3)
    constraint!(pre, :state; lb=[0, 0, 0], label=:all)
    state!(pre, 2; replace=true)
    issues = constraints_issues(pre)
    @test length(issues) == 2
    @test any(occursin(":x3", i.msg) for i in issues)
    @test any(occursin(":all", i.msg) for i in issues)
    # control removed: requirement issue
    pre = base_pre()
    constraint!(pre, :control; lb=0)
    remove_control!(pre)
    issues = constraints_issues(pre)
    @test length(issues) == 1 && occursin("control", issues[1].msg)
end

@testset "nonlinear: assembly" begin
    pre = base_pre()
    constraint!(pre, :path; f=c!, lb=0, ub=1, label=:p1)
    constraint!(pre, :boundary; f=b!, lb=[0, 1], ub=[0, 1], label=:ends)
    constraint!(pre, :path; f=c2!, lb=[-1, -2], ub=[1, 2], label=:p2)
    cs = assemble_constraints(pre)
    @test keys(cs) == (:path, :boundary)
    p = cs.path
    @test p isa NonlinearBlock
    @test p.lb == [0.0, -1.0, -2.0] && p.ub == [1.0, 1.0, 2.0]
    @test p.labels == [[:p1], [:p2], [:p2]]
    @test p.rows[:p1] == [1] && p.rows[:p2] == [2, 3]
    val = zeros(3)
    x = [1.0, 2.0]
    p.f!(val, 0.0, x, 3.0, nothing)
    @test val == [4.0, 2.0, 9.0]
    @test allocs(p.f!, val, 0.0, x, 3.0, nothing) == 0
    b = cs.boundary
    val = zeros(2)
    b.f!(val, [1.0, 0.0], [5.0, 0.0], nothing)
    @test val == [1.0, 5.0]
    @test dimension(b) == 2
end

@testset "empty blocks and mixed element types" begin
    for k in
        (StateBox(), ControlBox(), VariableBox(), PathConstraint(), BoundaryConstraint())
        blk = empty_block(k)
        @test dimension(blk) == 0
        @test isempty(blk.labels)
    end
    empty_block(PathConstraint()).f!(Float64[], 0.0, 1.0, nothing, nothing)
    pre = base_pre()
    constraint!(pre, :state; rg=1, lb=0.0f0)
    constraint!(pre, :state; rg=2, lb=big(1))
    blk = assemble_constraints(pre).state
    @test eltype(blk.lb) == BigFloat
    @test assemble_constraints(PreModel()) == NamedTuple()
end

@testset "hash consistent with ==" begin
    pre1, pre2 = base_pre(), base_pre()
    for pre in (pre1, pre2)
        constraint!(pre, :state; rg=1, lb=0)
        constraint!(pre, :path; f=c!, lb=0)
    end
    for l in (:state_1, :path_1)
        @test pre1.constraints[l] == pre2.constraints[l]
        @test hash(pre1.constraints[l]) == hash(pre2.constraints[l])
    end
end

# from the review of pull request #4
@testset "box declarations: -0.0 and 0.0, wide bounds, unknown keywords" begin
    pre1, pre2 = base_pre(), base_pre()
    constraint!(pre1, :state; rg=1, lb=0.0)
    constraint!(pre2, :state; rg=1, lb=-0.0)
    d1, d2 = pre1.constraints[:state_1], pre2.constraints[:state_1]
    @test (d1 == d2) == (hash(d1) == hash(d2))
    pre = base_pre()
    constraint!(pre, :state; rg=1, lb=big"1.0000000000000000000001", label=:a)
    constraint!(pre, :state; rg=1, ub=big(1), label=:b)
    issues = constraints_issues(pre)
    @test length(issues) == 1
    @test occursin(":a, :b", issues[1].msg) && occursin("component x₁", issues[1].msg)
    @test_throws IncorrectArgument constraint!(pre, :state; lb=0, upper=1)
    @test_throws IncorrectArgument constraint!(pre, :path; f=c!, lb=0, upper=1)
    @test OptimalControlModels.Constraints.declaration_kind(d1) === StateBox()
end
