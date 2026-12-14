"""
    OptimalControlModels.Quantum

Quantum optimal control problems: closed quantum systems on a product of sites, with a
Hamiltonian that is a sum of local terms. Such a problem is a `quModel`, built from a `PreModel`
whose state is declared with `quantum_state!`, or written with `@def`.

```julia
using OptimalControlModels
using OptimalControlModels.Quantum
```

The rest of the package does not know this module, which adds methods to its functions. See the
page on quantum models in the documentation.
"""
module Quantum

using Compat: @compat
# the modules of the package, seen as `..Basics` by those of this one
using ..OptimalControlModels:
    Abstract,
    Arguments,
    Basics,
    Constraints,
    Definitions,
    Display,
    Dynamics,
    Editing,
    Models,
    Objective,
    PreModels,
    Resolution,
    Solutions,
    Syntax,
    TestKit,
    Times

include("Operators.jl")
include("Schrodinger.jl")
include("Functionals.jl")
include("QuantumSetters.jl")
include("QuantumConstraints.jl")
include("QuantumModels.jl")
include("QuantumSyntax.jl")
include("QuantumResolution.jl")
include("Hamiltonians.jl")
include("QuantumAbstract.jl")
include("QuantumDisplay.jl")
include("QuantumSolutions.jl")
include("QuantumTestKit.jl")
include("QuantumWorkload.jl")

using .Operators
using .Schrodinger
using .Functionals
using .QuantumSetters
using .QuantumConstraints
using .QuantumModels

# User API
export quModel
export quantum_state!, initial_state!, remove_initial_state!, operator!, remove_operator!
export hamiltonian_term!, update_hamiltonian_term!, remove_hamiltonian_term!
export site_dimensions, site_count, state_count, state_shape, initial_state
export hamiltonian_terms, hamiltonian_term, hamiltonian_coefficients, locality, operators
export hamiltonian_matrix, is_drift, is_constant
export input_cost, has_input_cost
export GateInfidelity, TransferInfidelity, Expectation
export gate_infidelity, transfer_infidelity, expectation
export spin_matrices, ladder_matrix, basis_state, basis_states

# Developer API: public, not exported
@compat public Operators,
LocalOperator, OperatorFamily, operator_parts, operator_families,
embed
@compat public Schrodinger, QuantumSetters, QuantumModels
@compat public QuantumState, state_size, component_index
@compat public FixedInitialState, initial_value
@compat public HamiltonianTerm, SchrodingerDynamics
@compat public Functionals, AbstractFunctional, functional_issues, InputCostTerm
@compat public QuantumConstraints, QuantumTestKit
@compat public InputConstraint, StaticConstraint, PointConstraint
@compat public InputShape, StaticShape, PointShape
@compat public PointDeclaration, PointBlock, StateEntries

end # module
