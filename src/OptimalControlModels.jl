"""
    OptimalControlModels

Description of optimal control problems through a functional API:
`PreModel` → setters → `build` → model → getters.

The package holds the mathematics of a problem and nothing else; see the
specification in the documentation.
"""
module OptimalControlModels

using Compat: @compat
using DocStringExtensions
using LinearAlgebra: LinearAlgebra
using OrderedCollections: OrderedDict

include("Basics.jl")
include("Arguments.jl")
include("Times.jl")
include("Dynamics.jl")
include("Objective.jl")
include("PreModels.jl")

using .Basics
using .Arguments
using .Times
using .Dynamics
using .Objective
using .PreModels

# User API
export Dimension, ctNumber
export OCMException, IncorrectArgument, PreconditionError, InconsistentModel, Issue
export TimeDependence, Autonomous, NonAutonomous
export ControlDependence, WithControl, ControlFree
export VariableDependence, WithVariable, NoVariable
export ParameterDependence, WithParameter, NoParameter
export is_autonomous, is_nonautonomous, has_control, is_control_free, has_variable,
    has_parameter
export name, dimension, components
export PreModel
export time!, state!, control!, variable!, dynamics!, objective!, time_dependence!,
    definition!

# Developer API: public, not exported
@compat public Basics, Arguments, Times
@compat public AbstractArgument, TimeArgument, StateArgument, ControlArgument,
    VariableArgument, ArgumentLayout, path_slots, endpoint_slots, default_components,
    check_names, argument_names
@compat public AbstractTimePoint, FixedTime, FreeTime, TimeRegistry, time_value, is_fixed,
    is_free, time_index, initial_point, final_point, interior_points
@compat public Dynamics, Objective, PreModels
@compat public AbstractDynamics, FullDynamics, PartialDynamics, Stacked, dynamics_parts,
    assemble_dynamics, dynamics_issues
@compat public AbstractObjectiveTerm, MayerTerm, LagrangeTerm, ObjectiveFunction, find_term,
    has_term, terms
@compat public is_declared, declared_names
@compat public AbstractDefinition, EmptyDefinition, ExpressionDefinition

end # module
