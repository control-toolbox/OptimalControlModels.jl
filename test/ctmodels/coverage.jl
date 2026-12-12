# Coverage of CTModels: the part of its API that describes problems, and the tests of that
# part, adapted to OCM (source: control-toolbox/CTModels.jl, v0.21.4, MIT licence, see LICENSE in
# this folder).
#
# - names.jl: every exported name of CTModels, and what it is in OCM;
# - setters.jl, models.jl: the tests;
# - differences.jl: what the two packages do not do in the same way.
#
# Adaptations: arguments of dimension 1 are scalars in callbacks, absent ones are `nothing`;
# objects are read with the getters, not through internal fields and functions; the exact text
# of messages and displays is not compared.
#
# Test files of CTModels (test/suite):
# - building (15 files), components (3), integration/test_ocp: ported;
# - models: test_model, test_constraint_rows, test_variable_control_checks and
#   test_unnamed_labels ported; test_hamiltonians, test_build_examodel outside OCM;
# - display: test_print, and the values of test_inspection_callables, ported; test_type_show
#   not ported (text of types that OCM does not have);
# - init, plotting, serialization, solutions, extensions, meta: outside OCM.

# A complete pre-model, with the parts asked for.
function ct_pre(;
    n=2,
    m=1,
    q=0,
    time=(t0=0.0, tf=1.0),
    autonomous=false,
    dynamics=(r, t, x, u, v) -> (r.=x; nothing),
    objective=true,
)
    pre = PreModel()
    q > 0 && variable!(pre, q)
    time!(pre; time...)
    state!(pre, n)
    m > 0 && control!(pre, m)
    isnothing(dynamics) || dynamics!(pre, dynamics)
    objective && objective!(pre, :min; mayer=(x0, xf, v) -> 0.0)
    time_dependence!(pre; autonomous=autonomous)
    return pre
end

include("names.jl")

@testset "names" begin
    renamed, absent = first.(CT_RENAMED), first.(CT_ABSENT)
    @test allunique([CT_SAME; renamed; absent])
    public(s) = isdefined(OCM, s) && (VERSION < v"1.11" || Base.ispublic(OCM, s))
    for s in [CT_SAME; reduce(vcat, last.(CT_RENAMED))]
        public(s) || @info "name of CTModels without equivalent" s
        @test public(s)
    end
    # `Times` is a submodule of OCM, without relation to the alias of CTModels;
    # `interpolation`, `costate` and `time_grid` are getters of OCM's trajectories and solutions,
    # with another form than in CTModels' solutions
    @test filter(s -> isdefined(OCM, s), absent) ==
        [:Times, :interpolation, :costate, :time_grid]
end

@testset "setters" include("setters.jl")
@testset "models" include("models.jl")
@testset "differences" include("differences.jl")
