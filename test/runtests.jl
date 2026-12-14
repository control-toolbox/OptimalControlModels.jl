using OptimalControlModels
using OptimalControlModels.Quantum
using OptimalControlModels: Basics, Arguments, Times
# public, not exported
using OptimalControlModels:
    Issue, AbstractModel, Model, name, dimension, components, arguments
using CTBase: CTBase
using Test
using Logging
using Aqua

const OCM = OptimalControlModels

# allocations of a call, measured after a warm-up call, in a function (not global scope)
# (typed varargs: on Julia 1.10, a plain `args...` is not specialised and allocates)
function allocs(f::F, args::Vararg{Any,N}) where {F,N}
    f(args...)
    return @allocated f(args...)
end

# A wrong size in a function that a GPU kernel may call: no string is built, so not one of the
# exceptions of CTBase. The message can be shown.
function is_lazy_size_error(f)
    e = try
        f()
        nothing
    catch e
        e
    end
    return e isa DimensionMismatch &&
           e.msg isa LazyString &&
           contains(sprint(showerror, e), "size") | contains(sprint(showerror, e), "length")
end

# the reasons of the inconsistencies of a pre-model
reasons(pre) = [i.msg for i in validate(pre)]

# A definition of another package: a block of code, which it copies. It has an expression and a
# text in the display.
struct BlockDefinition <: OCM.AbstractDefinition
    expr::Expr
    BlockDefinition(ex::Expr) = new(deepcopy(ex))
end
Base.copy(d::BlockDefinition) = BlockDefinition(d.expr)
Base.:(==)(a::BlockDefinition, b::BlockDefinition) = a.expr == b.expr
Base.hash(d::BlockDefinition, h::UInt) = hash(d.expr, hash(:BlockDefinition, h))
OCM.expression(d::BlockDefinition) = deepcopy(d.expr)
OCM.Display.definition_text(d::BlockDefinition) = "block $(d.expr)"

@testset "OptimalControlModels" begin
    @testset "Basics" include("test_basics.jl")
    @testset "Arguments" include("test_arguments.jl")
    @testset "Times" include("test_times.jl")
    @testset "Trajectories" include("test_trajectories.jl")
    @testset "Operators" include("test_operators.jl")
    @testset "Setters" include("test_setters.jl")
    @testset "Constraints" include("test_constraints.jl")
    @testset "Models" include("test_models.jl")
    @testset "Solutions" include("test_solutions.jl")
    @testset "Quantum models" include("test_quantum.jl")
    @testset "Quantum costs and constraints" include("test_quantum_constraints.jl")
    @testset "Editing" include("test_editing.jl")
    @testset "Editing numbers" include("test_numbers.jl")
    @testset "Display" include("test_display.jl")
    @testset "TestKit" include("test_testkit.jl")
    @testset "API" include("test_api.jl")
    @testset "Abstract syntax" include("test_abstract.jl")
    @testset "Abstract updates" include("test_update.jl")
    @testset "Abstract syntax of quantum models" include("test_quantum_abstract.jl")
    @testset "Records and display of quantum models" include("test_quantum_records.jl")
    @testset "TestKit of quantum models" include("test_quantum_testkit.jl")
    @testset "Solutions of quantum models" include("test_quantum_solutions.jl")
    @testset "CTParser coverage" include("ctparser/coverage.jl")
    @testset "Extension" include("test_extension.jl")
    @testset "Interface" include("test_interface.jl")
    @testset "Pre-model" include("test_premodel.jl")
    @testset "Type-level data" include("test_typelevel.jl")
    @testset "Setter inputs" include("test_inputs.jl")
    @testset "Reports" include("test_reports.jl")
    @testset "CTModels coverage" include("ctmodels/coverage.jl")
    @testset "Domain submodule" include("test_domains.jl")
    @testset "Meta" include("test_meta.jl")
    @testset "Aqua" begin
        Aqua.test_all(OptimalControlModels)
    end
end
