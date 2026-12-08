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
using OrderedCollections: OrderedDict

include("Basics.jl")
include("Arguments.jl")
include("Times.jl")
include("Dynamics.jl")
include("Objective.jl")
include("PreModels.jl")
include("Constraints.jl")
include("Models.jl")
include("Editing.jl")
include("Syntax.jl")
include("Resolution.jl")
include("Definitions.jl")
include("Abstract.jl")
include("Display.jl")
include("TestKit.jl")
include("Quantum/Quantum.jl")
include("Workload.jl")

using .Basics
using .Basics: map_functions
using .Arguments
using .Times
using .Dynamics
using .Objective
using .PreModels
using .Constraints
using .Models
using .Editing
using .Abstract
using .Definitions:
    StatementRecord, StatementDefinition, statements, has_complete_definition
using .Display
using .Display:
    show_math,
    term_text,
    declaration_text,
    dynamics_text,
    definition_text,
    DisplayNames,
    default_names,
    path_arguments,
    endpoint_arguments,
    shape_arguments,
    argument_name,
    component_names

# User API
export OCMException, IncorrectArgument, PreconditionError, InconsistentModel, ParsingError
export @def, @update, @update!
export TimeDependence, Autonomous, NonAutonomous
export ControlDependence, WithControl, ControlFree
export VariableDependence, WithVariable, NoVariable
export ParameterDependence, WithParameter, NoParameter
export is_autonomous,
    is_nonautonomous, has_control, is_control_free, has_variable, has_parameter
export Issue, AbstractModel, Model, name, dimension, components, arguments
export PreModel, build, validate
export time!,
    state!,
    control!,
    variable!,
    dynamics!,
    objective!,
    time_dependence!,
    definition!,
    constraint!,
    time_point!,
    argument!
export remove_argument!, remove_control!, remove_variable!, remove_time_point!
export remove_constraint!,
    update_constraint!, add_constraint, remove_constraint, update_constraint, rebuild
export time_name, state, control, variable
export state_dimension, state_name, state_components
export control_dimension, control_name, control_components
export variable_dimension, variable_name, variable_components
export times,
    initial_time,
    final_time,
    initial_time_name,
    final_time_name,
    has_fixed_initial_time,
    has_free_initial_time,
    has_fixed_final_time,
    has_free_final_time,
    initial_time_index,
    final_time_index
export time_point, time_points
export dynamics, dynamics_parts, dynamics_declaration, extension_arguments
export objective, criterion, mayer, lagrange, has_mayer_cost, has_lagrange_cost
export constraints,
    constraint_kinds,
    has_constraints,
    constraint_block,
    dim_constraints,
    constraint,
    constraint_labels,
    constraint_rows,
    constraint_bounds,
    constraint_function,
    has_default_label
export lower_bounds, upper_bounds, row_labels, rows, component_indices, block_function
export path_constraints_nl,
    boundary_constraints_nl,
    state_constraints_box,
    control_constraints_box,
    variable_constraints_box
export dim_path_constraints_nl,
    dim_boundary_constraints_nl,
    dim_state_constraints_box,
    dim_control_constraints_box,
    dim_variable_constraints_box
export time_dependence, control_dependence, variable_dependence, parameter_dependence
export definition, has_abstract_definition, expression
export unsupported_members, check_supported

# Developer API: public, not exported
@compat public Quantum
@compat public Basics, Arguments, Times
@compat public map_functions, map_functions!
@compat public REFERENCE_KINDS, REFERENCE_TERMS, REFERENCE_DYNAMICS
@compat public AbstractArgument,
TimeArgument,
StateArgument,
ControlArgument,
VariableArgument,
default_components,
check_names,
argument_names,
is_time_dependent
@compat public AbstractTimePoint,
FixedTime,
FreeTime,
TimeRegistry,
time_value,
is_fixed,
is_free,
time_index,
initial_point,
final_point,
interior_points,
find_point
@compat public Dynamics, Objective, PreModels
@compat public AbstractDynamics,
FullDynamics, PartialDynamics, Stacked, assemble_dynamics,
dynamics_issues
@compat public AbstractObjectiveTerm,
MayerTerm, LagrangeTerm, ObjectiveFunction, find_term, has_term,
terms
@compat public is_declared, declared_names, argument
@compat public AbstractDefinition,
EmptyDefinition,
ExpressionDefinition,
StatementDefinition,
StatementRecord,
statements,
current_definition,
has_complete_definition
@compat public Constraints, Models, Editing, Display, TestKit
@compat public show_math,
term_text,
declaration_text,
dynamics_text,
definition_text,
DisplayNames,
default_names,
path_arguments,
endpoint_arguments,
shape_arguments,
argument_name,
component_names
@compat public AbstractConstraintKind,
AbstractBoxKind,
AbstractNonlinearKind,
StateBox,
ControlBox,
VariableBox,
PathConstraint,
BoundaryConstraint,
AbstractShape,
PathShape,
EndpointShape,
AbstractConstraintDeclaration,
BoxDeclaration,
NonlinearDeclaration,
AbstractConstraintBlock,
BoxBlock,
NonlinearBlock,
constraint_kind,
kind_symbol,
declare,
requires,
assemble,
kind_issues,
signature,
empty_block,
declaration_kind,
declaration_keywords,
check_bounds,
known_kinds,
box_argument,
constraint_range,
accepted_keywords,
block_kind

end # module
