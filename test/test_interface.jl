# The kind interface and the display hooks: defaults, fallbacks and core checks, with
# minimal kinds defined here (review findings 1, 2, 5, 6, 23, 26).
module MinimalKinds

using OptimalControlModels
using OptimalControlModels: Constraints, Display, Issue
using OptimalControlModels.Constraints:
    kind_symbol, signature, accepted_keywords, declare, assemble, empty_block, block_kind
using OptimalControlModels.Constraints:
    AbstractConstraintKind,
    AbstractNonlinearKind,
    AbstractConstraintDeclaration,
    AbstractConstraintBlock,
    AbstractShape

# A nonlinear kind reusing everything of AbstractNonlinearKind: 3 methods.
struct Mixed <: AbstractNonlinearKind end
Constraints.constraint_kind(::Val{:mixed_test}) = Mixed()
Constraints.kind_symbol(::Mixed) = :mixed_test
Constraints.signature(::Mixed) = Constraints.PathShape()

# A nonlinear kind with a new shape (printed with the fallback `…`).
struct Odd <: AbstractNonlinearKind end
struct OddShape <: AbstractShape end
Constraints.constraint_kind(::Val{:odd_test}) = Odd()
Constraints.kind_symbol(::Odd) = :odd_test
Constraints.signature(::Odd) = OddShape()

# A new kind with the 6 required methods only (plus accepted_keywords); its block has
# no field `kind` and no `show_math`.
struct Bare <: AbstractConstraintKind end
struct BareDeclaration{T} <: AbstractConstraintDeclaration
    kind::Bare
    lb::Vector{T}
    ub::Vector{T}
end
struct BareBlock <: AbstractConstraintBlock
    lb::Vector{Float64}
end
Constraints.constraint_kind(::Val{:bare_test}) = Bare()
Constraints.kind_symbol(::Bare) = :bare_test
Constraints.accepted_keywords(::Bare) = (:lb, :ub)
function Constraints.declare(kind::Bare, pre::PreModel; lb=nothing, ub=nothing)
    l, u = Constraints.check_bounds(lb, ub, "bare")
    return BareDeclaration(kind, l, u)
end
Constraints.declaration_keywords(d::BareDeclaration) = (lb=d.lb, ub=d.ub)
function Constraints.assemble(::Bare, decls::AbstractVector{<:Pair}, pre::PreModel)
    return BareBlock(reduce(vcat, (last(p).lb for p in decls); init=Float64[]))
end
Constraints.empty_block(::Bare) = BareBlock(Float64[])
Constraints.block_kind(::BareBlock) = Bare()

# Two kinds that store their declarations as `Bare`: the block of `:methods_test` has methods
# instead of the fields `labels` and `rows`; that of `:rowless_test` keeps no row of a label.
struct Like{S} <: AbstractConstraintKind end
struct LikeDeclaration{K<:Like} <: AbstractConstraintDeclaration
    kind::K
    lb::Vector{Float64}
    ub::Vector{Float64}
end
struct MethodsBlock <: AbstractConstraintBlock
    lb::Vector{Float64}
    ub::Vector{Float64}
    owners::Vector{Symbol}
end
struct RowlessBlock <: AbstractConstraintBlock
    lb::Vector{Float64}
    ub::Vector{Float64}
    labels::Vector{Vector{Symbol}}
    rows::Dict{Symbol,Vector{Int}}
end
Constraints.constraint_kind(::Val{:methods_test}) = Like{:methods_test}()
Constraints.constraint_kind(::Val{:rowless_test}) = Like{:rowless_test}()
Constraints.kind_symbol(::Like{S}) where {S} = S
Constraints.accepted_keywords(::Like) = (:lb, :ub)
function Constraints.declare(kind::Like, pre::PreModel; lb=nothing, ub=nothing)
    return LikeDeclaration(kind, Constraints.check_bounds(lb, ub, "like")...)
end
Constraints.declaration_keywords(d::LikeDeclaration) = (lb=d.lb, ub=d.ub)
function Constraints.assemble(
    ::Like{:methods_test}, decls::AbstractVector{<:Pair}, pre::PreModel
)
    return MethodsBlock(
        reduce(vcat, (d.lb for (_, d) in decls)),
        reduce(vcat, (d.ub for (_, d) in decls)),
        reduce(vcat, (fill(l, length(d.lb)) for (l, d) in decls)),
    )
end
function Constraints.assemble(
    ::Like{:rowless_test}, decls::AbstractVector{<:Pair}, pre::PreModel
)
    return RowlessBlock(Float64[], Float64[], [], Dict(l => Int[] for (l, _) in decls))
end
Constraints.block_kind(::MethodsBlock) = Like{:methods_test}()
Constraints.block_kind(::RowlessBlock) = Like{:rowless_test}()
Constraints.row_labels(b::MethodsBlock) = [[l] for l in b.owners]
Constraints.rows(b::MethodsBlock, label::Symbol) = findall(==(label), b.owners)

# A kind with nothing but its symbol: missing methods are named in the errors.
struct Empty <: AbstractConstraintKind end
struct Nameless <: AbstractNonlinearKind end   # no kind_symbol, no signature
Constraints.constraint_kind(::Val{:nameless_test}) = Nameless()

# A declaration whose constructor is not the default one: the generic copy cannot work.
struct Derived <: AbstractConstraintDeclaration
    kind::Bare
    lb::Vector{Float64}
    n::Int
    Derived(kind, lb) = new(kind, lb, length(lb))
end

# A parametric kind: one family under one symbol, no clash.
struct Weighted{W} <: AbstractNonlinearKind end
Constraints.kind_symbol(::Weighted) = :weighted_test
Constraints.signature(::Weighted) = Constraints.PathShape()

# Display hooks written with an untyped `names`, as documented: no ambiguity.
using OptimalControlModels.Display: show_math, term_text, dynamics_text
function Display.show_math(io::IO, ::Bare, b::BareBlock, names)
    return print(io, "\n      bare ", length(b.lb))
end
struct MyTerm <: OptimalControlModels.AbstractObjectiveTerm end
Display.term_text(::MyTerm, names) = "my"
Constraints.constraint_kind(::Val{:empty_test}) = Empty()
Constraints.kind_symbol(::Empty) = :empty_test

# A kind registered under a symbol that is not its own.
struct Liar <: AbstractNonlinearKind end
Constraints.constraint_kind(::Val{:liar_test}) = Liar()
Constraints.kind_symbol(::Liar) = :path

# Two kind types with the same symbol (two packages registering :twin_test).
struct TwinA <: AbstractNonlinearKind end
struct TwinB <: AbstractNonlinearKind end
Constraints.kind_symbol(::TwinA) = :twin_test
Constraints.kind_symbol(::TwinB) = :twin_test
Constraints.signature(::TwinA) = Constraints.PathShape()
Constraints.signature(::TwinB) = Constraints.PathShape()

# A dynamics form and a definition core does not know.
struct OtherForm <: OptimalControlModels.AbstractDynamics end
struct OtherDefinition <: OptimalControlModels.AbstractDefinition end

end # module

using .MinimalKinds
using .MinimalKinds: OtherForm, OtherDefinition
using OptimalControlModels: Constraints, Display
using OptimalControlModels.Constraints: accepted_keywords, block_kind, declare, empty_block
using OptimalControlModels.Display:
    show_math,
    DisplayNames,
    default_names,
    argument_name,
    component_names,
    path_arguments,
    endpoint_arguments,
    shape_arguments,
    dynamics_text,
    definition_text,
    term_text

function base_pre(; control=true, variable=false)
    pre = PreModel()
    variable && variable!(pre, 1, "w")
    time!(pre; t0=0, tf=1)
    state!(pre, 2, "x", ["r", "s"])
    control && control!(pre, 1)
    dynamics!(pre, (dx, t, x, u, v) -> (dx.=0; nothing))
    objective!(pre, :min; mayer=(x0, xf, v) -> xf[1])
    time_dependence!(pre; autonomous=true)
    return pre
end
c1!(val, t, x, u, v) = (val[1]=x[1]; nothing)

# finding 1 of the independent review of v0.1.0
@testset "keywords checked by core" begin
    @test Constraints.accepted_keywords(OCM.StateBox()) == (:rg, :lb, :ub)
    @test Constraints.accepted_keywords(OCM.PathConstraint()) == (:f, :lb, :ub, :codim_f)
    pre = base_pre()
    e = try
        constraint!(pre, :state; rg=1, lb=0, f=c1!)
    catch e
        e
    end
    @test e isa IncorrectArgument &&
        occursin("f not accepted by a constraint of kind :state", e.msg)
    @test occursin("rg, lb, ub", e.suggestion)
    @test_throws IncorrectArgument constraint!(pre, :state; rg=1, lb=0, codim_f=1)
    @test_throws IncorrectArgument constraint!(pre, :path; f=c1!, lb=0, rg=1)
    e = try
        constraint!(pre, :path; f=c1!, lb=0, foo=1, bar=2)
    catch e
        e
    end
    @test e isa IncorrectArgument && occursin("keywords foo, bar", e.msg)
    # an extension kind: the same error, never a MethodError
    @test_throws IncorrectArgument constraint!(pre, :bare_test; lb=0, rg=1)
    constraint!(pre, :bare_test; lb=0, label=:b)
    @test_throws IncorrectArgument update_constraint!(pre, :b; codim_f=1)
    e = try
        update_constraint!(pre, :b; label=:c)
    catch e
        e
    end
    @test e isa IncorrectArgument && startswith(e.suggestion, "use one of")
    update_constraint!(pre, :b; ub=2)
    @test constraint(pre, :b).ub == [2.0]
    # codim_f of a nonlinear kind still passes update_constraint!
    constraint!(pre, :path; f=c1!, lb=0, label=:p)
    update_constraint!(pre, :p; lb=[0, 0], codim_f=2)
    @test_throws IncorrectArgument update_constraint!(pre, :p; codim_f=3)
end

# finding 2 of the independent review of v0.1.0
@testset "generic ==, hash, copy of declarations" begin
    d = MinimalKinds.BareDeclaration(MinimalKinds.Bare(), [0.0], [1.0])
    d2 = copy(d)
    @test d2 == d && hash(d2) == hash(d) && d2.lb !== d.lb
    @test d != MinimalKinds.BareDeclaration(MinimalKinds.Bare(), [-0.0], [1.0])
    @test hash(d) != hash(MinimalKinds.BareDeclaration(MinimalKinds.Bare(), [-0.0], [1.0]))
    # different type constructors are never equal
    b = OCM.BoxDeclaration(OCM.StateBox(), nothing, [0.0], [1.0])
    @test b != d && copy(b) == b
    n1 = OCM.NonlinearDeclaration(OCM.PathConstraint(), c1!, [0.0], [1.0])
    @test n1 == OCM.NonlinearDeclaration(OCM.PathConstraint(), c1!, [0.0], [1.0])
    @test n1 !=
        OCM.NonlinearDeclaration(OCM.PathConstraint(), (v, a...) -> nothing, [0.0], [1.0])
    # same values in another element type: equal, same hash
    @test b == OCM.BoxDeclaration(OCM.StateBox(), nothing, [0.0f0], [1.0f0])
    @test hash(b) == hash(OCM.BoxDeclaration(OCM.StateBox(), nothing, [0.0f0], [1.0f0]))
    e = try
        copy(MinimalKinds.Derived(MinimalKinds.Bare(), [0.0]))
    catch e
        e
    end
    @test e isa NotImplemented && occursin("Base.copy", e.required_method)
    # a model shares no declaration with what is read from it (scenario A of the review)
    pre = base_pre()
    constraint!(pre, :bare_test; lb=0, label=:b)
    ocp = build(pre)
    constraint(ocp, :b).lb[1] = -5.0
    @test constraint(ocp, :b).lb == [0.0]
    pre.constraints[:b].lb[1] = -7.0
    @test constraint(ocp, :b).lb == [0.0]
    @test build(PreModel(ocp)) == ocp && hash(build(PreModel(ocp))) == hash(ocp)
    # -0.0 and 0.0 (scenario B): == and hash agree
    a = build(base_pre())
    pa = PreModel(a)
    constraint!(pa, :bare_test; lb=0.0)
    pb = PreModel(a)
    constraint!(pb, :bare_test; lb=-0.0)
    A, B = build(pa), build(pb)
    @test (A == B) == (hash(A) == hash(B))
end

# finding 6 of the independent review of v0.1.0
@testset "defaults and missing methods" begin
    @test OCM.requires(MinimalKinds.Bare()) == ()
    @test OCM.kind_issues(MinimalKinds.Bare(), Pair{Symbol,Any}[], PreModel()) == Issue[]
    # a kind reusing AbstractNonlinearKind: 3 methods are enough
    pre = base_pre()
    constraint!(pre, :mixed_test; f=c1!, lb=0, ub=1, label=:m)
    ocp = build(pre)
    @test dim_constraints(ocp, :mixed_test) == 1
    @test dim_constraints(build(base_pre()), :mixed_test) == 0
    @test build(PreModel(ocp)) == ocp
    # a kind with nothing: each missing method is named
    for (f, call) in (
        (:accepted_keywords, () -> constraint!(base_pre(), :empty_test)),
        (:empty_block, () -> constraint_block(build(base_pre()), :empty_test)),
        (:declare, () -> declare(MinimalKinds.Empty(), PreModel())),
        (
            :assemble,
            () -> OCM.assemble(MinimalKinds.Empty(), Pair{Symbol,Any}[], PreModel()),
        ),
        (:kind_symbol, () -> constraint!(base_pre(), :nameless_test; f=c1!, lb=0)),
        (:signature, () -> OCM.signature(MinimalKinds.Nameless())),
    )
        e = try
            call()
        catch e
            e
        end
        @test e isa NotImplemented &&
            occursin("no method $f", e.msg) &&
            startswith(e.required_method, string(f))
    end
    # requirements checked by core at build for every kind (the box below loses its control)
    pre = base_pre()
    constraint!(pre, :control; lb=0, label=:u_box)
    constraint!(pre, :mixed_test; f=c1!, lb=0)
    remove_control!(pre)
    is = validate(pre)
    @test count(i -> occursin("need the control", i.msg), is) == 1
end

# finding 5 of the independent review of v0.1.0
@testset "display hooks" begin
    pre = base_pre(; variable=true)
    constraint!(pre, :bare_test; lb=0, label=:b)
    constraint!(pre, :odd_test; f=c1!, lb=0, label=:o)
    ocp = build(pre)
    @test Constraints.block_kind(constraint_block(ocp, :bare_test)) == MinimalKinds.Bare()
    @test_throws NotImplemented constraint_function(ocp, :b)   # declarations without f
    text = sprint(show, MIME"text/plain"(), ocp)
    @test occursin("bare_test (1 row)\n      bare 1", text)
    @test Display.term_text(MinimalKinds.MyTerm(), default_names()) == "my"
    # the fallback when the kind has no show_math
    @test sprint(
        show_math, MinimalKinds.Empty(), MinimalKinds.BareBlock([0.0]), default_names()
    ) == "\n      BareBlock"
    @test occursin(":o  0.0 ≤ odd_test(…)", text)
    # the names object
    nm = OCM.Display._names(ocp)
    @test nm isa DisplayNames
    @test is_autonomous(nm)       # the constructor without the time dependence shows the time
    @test !is_autonomous(
        DisplayNames(
            nm.names, nm.components, nm.extensions, nm.timed, true, true, nm.formulas
        ),
    )
    @test argument_name(nm, :state) == "x" && argument_name(nm, :time) == "t"
    @test argument_name(nm, :initial_time) == "t0" && argument_name(nm, :nope) == "nope"
    @test component_names(nm, :state) == ["r", "s"] &&
        component_names(nm, :nope) == String[]
    @test path_arguments(nm) == "x(t), u(t), w"     # autonomous: no t
    @test endpoint_arguments(nm) == "x(t0), x(tf), w"
    @test shape_arguments(OCM.PathShape(), nm) == path_arguments(nm)
    @test shape_arguments(MinimalKinds.OddShape(), nm) == "…"
    nm0 = OCM.Display._names(build(base_pre(; control=false)))
    @test path_arguments(nm0) == "x(t)"
    @test path_arguments(default_names()) == "t, x(t), u(t), v"
    @test Display.term_text(OCM.MayerTerm((x0, xf, v) -> 0), nm0) == "g(x(t0), x(tf))"
    @test Display.term_text(:other, nm0) == "Symbol"
    # show_math: four arguments, and three with the default names
    @test sprint(show_math, OCM.StateBox(), OCM.empty_block(OCM.StateBox()), nm) == ""
end

# finding 23 of the independent review of v0.1.0
@testset "dispatch on forms, definitions, shapes" begin
    pre = base_pre()
    dynamics!(pre, OtherForm(); replace=true)
    e = try
        dynamics!(pre, 1, (dx, t, x, u, v) -> nothing)
    catch e
        e
    end
    @test e isa PreconditionError && occursin("OtherForm", e.msg)
    dynamics!(pre, 1, (dx, t, x, u, v) -> nothing; replace=true)
    @test dynamics_declaration(pre) isa OCM.PartialDynamics
    nm = default_names()
    @test Display.dynamics_text(OtherForm(), nm, 2) == "OtherForm"
    @test Display.dynamics_text(dynamics_declaration(pre), nm, 2) ==
        "dx/dt = f(t, x(t), u(t), v), given on rows 1; rows 2 missing"
    @test definition_text(OCM.EmptyDefinition()) === nothing
    @test definition_text(OtherDefinition()) == "OtherDefinition"
end

# finding 26 of the independent review of v0.1.0
@testset "kind symbols are global names" begin
    pre = base_pre()
    e = try
        constraint!(pre, :liar_test; f=c1!, lb=0)
    catch e
        e
    end
    @test e isa IncorrectArgument && occursin("has the symbol :path", e.msg)
    # declarations of one symbol with two kind types: an issue, not a silent merge
    pre.constraints[:a] = OCM.NonlinearDeclaration(MinimalKinds.TwinA(), c1!, [0.0], [1.0])
    pre.constraints[:b] = OCM.NonlinearDeclaration(MinimalKinds.TwinB(), c1!, [0.0], [1.0])
    is = validate(pre)
    @test length(is) == 1 && occursin("different kind types", is[1].msg)
    # one parametric family under one symbol is not a clash
    pre = base_pre()
    pre.constraints[:a] = OCM.NonlinearDeclaration(
        MinimalKinds.Weighted{1}(), c1!, [0.0], [1.0]
    )
    pre.constraints[:b] = OCM.NonlinearDeclaration(
        MinimalKinds.Weighted{2}(), c1!, [0.0], [1.0]
    )
    @test isempty(validate(pre))
end

@testset "a constraint read by its label, with the blocks of extensions" begin
    pre = base_pre()
    constraint!(pre, :bare_test; lb=0, label=:b)      # a block without labels, first
    constraint!(pre, :methods_test; lb=[1, 2], label=:m1)
    constraint!(pre, :methods_test; lb=3, label=:m2)
    constraint!(pre, :rowless_test; lb=0, label=:none)
    constraint!(pre, :state; rg=2, lb=4, label=:s)
    ocp = build(pre)
    @test constraint_rows(ocp, :s) == (:state, [2])
    @test constraint_bounds(ocp, :s) == ([4], [Inf])
    @test constraint_rows(ocp, :none) == (:rowless_test, Int[])
    @test constraint_bounds(ocp, :none) == (Float64[], Float64[])
    @test_throws PreconditionError constraint_rows(ocp, :nope)
    # without the incomplete block, that of methods is read
    ocp = remove_constraint(ocp, :b)
    @test constraint_rows(ocp, :m1) == (:methods_test, [1, 2])
    @test (@inferred constraint_bounds(ocp, :m2)) == ([3], [Inf])
end
