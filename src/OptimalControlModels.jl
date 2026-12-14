"""
    OptimalControlModels

Description of optimal control problems through a functional API:
`PreModel` → setters → `build` → model → getters.

The package holds the mathematics of a problem and nothing else; see the
specification in the documentation.

# Domain interface

A domain submodule (`Quantum`) adds a kind of problem: state, model type, statements of
`@def`. It uses the public API and the internal names listed in `DOMAIN_INTERFACE`, which
may change in any release, every change being recorded in `CHANGELOG.md` and `BREAKING.md`.
"""
module OptimalControlModels

using Compat: @compat
using OrderedCollections: OrderedDict

include("Basics.jl")
include("Arguments.jl")
include("Times.jl")
include("Trajectories/Trajectories.jl")
include("Dynamics.jl")
include("Objective.jl")
include("PreModels.jl")
include("Constraints.jl")
include("Models.jl")
include("Editing.jl")
include("Solutions/Solutions.jl")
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
using .Trajectories
using .Dynamics
using .Objective
using .PreModels
using .Constraints
using .Models
using .Solutions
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
export CTException,
    IncorrectArgument,
    PreconditionError,
    NotImplemented,
    InconsistentModel,
    InconsistentSolution,
    ParsingError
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
    constraint!,
    time_point!,
    argument!
export remove_argument!, remove_control!, remove_variable!, remove_time_point!
export with_bounds, with_times
export remove_constraint!,
    update_constraint!, add_constraint, remove_constraint, update_constraint, rebuild
export time_name, state, control, variable
export time_grid
export AbstractSolution, Solution, model, costate, costate_normalisation
export iterations, status, message, successful, infos
export constraints_violation, computed_violation
export has_multipliers, multipliers, multiplier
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
@compat public Basics, Arguments, Times, Trajectories, Solutions
@compat public AbstractTrajectory,
FunctionTrajectory,
ConstantTrajectory,
SampledTrajectory,
SelectedTrajectory,
AbstractInterpolation,
Linear,
PiecewiseConstant,
interpolation,
domain,
with_domain,
value_at,
value_at!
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
definition!,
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
multiplier_shape,
empty_block,
declaration_kind,
declaration_keywords,
check_bounds,
known_kinds,
box_argument,
constraint_range,
accepted_keywords,
block_kind

# ---------------------------------------------------------------------------------------
# Domain interface
# ---------------------------------------------------------------------------------------

"""
    DOMAIN_INTERFACE

The internal names of the core that a domain submodule (`src/Quantum/` today, any
`src/<Domain>/` tomorrow) may use, besides the public API: `hooks`, functions to which a
domain adds methods, and `helpers`, functions, types and constants it may call. Each is
written `"Module.name"`, `Module` being a submodule of the package.

**Domain interface**: for domain submodules, in this repository or in a fork. It is not
public: it may change in any release, and every change is recorded in `CHANGELOG.md` and
`BREAKING.md`, with the code to change. A test checks that a domain submodule uses no other
internal name of the core. See the chapter "Adding a domain submodule" of the developer guide.
"""
const DOMAIN_INTERFACE = (
    hooks=(
        "Abstract.apply_statement!",
        "Abstract.check_applied",
        "Abstract.check_constraint",
        "Abstract.described",
        "Abstract.endpoint_cost",
        "Abstract.equation!",
        "Abstract.integral_cost",
        "Abstract.missing_statement",
        "Abstract.name_times!",
        "Abstract.nonlinear_constraint!",
        "Abstract.order",
        "Abstract.removable",
        "Abstract.remove_name!",
        "Abstract.takes_time",
        "Abstract.used_times",
        "Arguments.implicit_names",
        "Arguments.is_complex",
        "Basics.map_callback",
        "Basics.obsolete_reason",
        "Basics.reads_time",
        "Basics.value_size",
        "Constraints.box_refusal",
        "Constraints.check_function",
        "Constraints.updated_keywords",
        "Definitions.current_argument",
        "Definitions.gives_interior_times",
        "Definitions.is_written",
        "Definitions.symbols!",
        "Display.argument_line",
        "Display.callback_text",
        "Display.component_strings",
        "Display.function_name",
        "Display.missing_setters",
        "Display.shown_dynamics",
        "Display.state_lines",
        "Display.title",
        "Editing.has_plain_bounds",
        "Editing.has_plain_fields",
        "Editing.time_issues",
        "Models.collect_callbacks",
        "Models.compared_parts",
        "Models.dynamics_setter",
        "Models.freeze",
        "Models.has_time",
        "Models.own_parts",
        "Models.state_issues",
        "Objective.cost_term",
        "Objective.is_cost",
        "Objective.term_issues",
        "PreModels.check_dynamics",
        "PreModels.cost_suggestion",
        "PreModels.is_part",
        "PreModels.part_issues",
        "PreModels.part_names",
        "Resolution.array_size",
        "Resolution.automatic_meanings!",
        "Resolution.checked_values",
        "Resolution.declared_meanings!",
        "Resolution.has_entries",
        "Resolution.has_interior_times",
        "Resolution.implicit_component",
        "Resolution.misplaced",
        "Resolution.part_lookup",
        "Resolution.part_meaning",
        "Resolution.prepare",
        "Resolution.prepared_reason",
        "Resolution.write_values!",
        "Solutions.arguments_along",
        "Solutions.arguments_at_ends",
        "Solutions.has_plain_arguments",
        "Solutions.label_parts",
        "Syntax.bind",
        "Syntax.is_role",
        "Syntax.read_argument",
        "Syntax.read_call",
        "Syntax.read_dynamics",
        "Syntax.read_equation",
        "Syntax.read_role",
        "Syntax.read_space",
        "Syntax.value",
        "TestKit.check_dynamics!",
        "TestKit.getter_modules",
        "TestKit.known_initial_state",
        "TestKit.state_sample",
        "TestKit.term_name",
    ),
    helpers=(
        "Abstract.Declared",
        "Abstract.check_derivatives",
        "Abstract.declare_statement!",
        "Abstract.is_outside",
        "Abstract.resolved_bound",
        "Abstract.resolved_formula",
        "Abstract.split_sides",
        "Abstract.statement_constraint!",
        "Arguments.SUBSCRIPTS",
        "Arguments.subscript",
        "Constraints.bounds_eltype",
        "Constraints.checked_range",
        "Constraints.function_bounds",
        "Definitions.current_item",
        "Definitions.statement_records",
        "Definitions.statement_times",
        "Display.bounds_text",
        "Display.count_text",
        "Display.number_text",
        "Display.rows_text",
        "Display.superscript",
        "Models.Callback",
        "Models.constraint_value",
        "Models.number_type",
        "Models.term_or_throw",
        "PreModels.AbstractPart",
        "PreModels.check_declared",
        "PreModels.check_name",
        "PreModels.check_new_names",
        "PreModels.check_once",
        "PreModels.copy_declarations",
        "Resolution.@statement_function",
        "Resolution.EndpointFunction",
        "Resolution.EndpointValue",
        "Resolution.NameTable",
        "Resolution.PathFunction",
        "Resolution.PathValue",
        "Resolution.ResolutionFailure",
        "Resolution.Resolved",
        "Resolution.call_reported",
        "Resolution.constant",
        "Resolution.fail_resolution",
        "Resolution.is_of_problem",
        "Resolution.length_error",
        "Resolution.lookup",
        "Resolution.meaning",
        "Resolution.meaning_of",
        "Resolution.names_of_problem",
        "Resolution.reference",
        "Resolution.reference_length",
        "Resolution.resolve",
        "Resolution.same_time",
        "Resolution.scalar_value",
        "Resolution.time_variable_name",
        "Syntax.Capture",
        "Syntax.Captured",
        "Syntax.Constant",
        "Syntax.DERIVATIVES",
        "Syntax.Derivative",
        "Syntax.Draft",
        "Syntax.EndPoints",
        "Syntax.PathPoint",
        "Syntax.Prepared",
        "Syntax.Reader",
        "Syntax.Site",
        "Syntax.StateFinal",
        "Syntax.StateInitial",
        "Syntax.StateInterior",
        "Syntax.StateNow",
        "Syntax.Statement",
        "Syntax.Variable",
        "Syntax.base_name",
        "Syntax.bound_names",
        "Syntax.capture_expr",
        "Syntax.close_end",
        "Syntax.derivative_of",
        "Syntax.explicit_keyword",
        "Syntax.fail_syntax",
        "Syntax.free_names",
        "Syntax.is_call",
        "Syntax.is_role_word",
        "Syntax.no_interpolation",
        "Syntax.open_end",
        "Syntax.read_components",
        "Syntax.show_interpolated",
        "Syntax.slot!",
        "Syntax.small!",
        "Syntax.statement_text",
        "Syntax.strip_block",
        "Syntax.strip_expr",
        "Syntax.substitute",
        "Syntax.superscript_dimension",
        "Syntax.text",
        "Syntax.undotted",
        "Syntax.walk",
        "Syntax.word_after",
        "TestKit.samples",
        "TestKit.try_check",
        "Times.on_point",
        "Times.renamed_points",
    ),
)

end # module
