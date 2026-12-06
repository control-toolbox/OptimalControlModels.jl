# Every name exported by the problem-description modules of CTModels v0.21.4 (Components,
# Building, Models), and where it is in OCM. CTModels is not a dependency: the list is a copy.

# Same name, same role. The methods and the form of the results can differ (dimensions of a
# pre-model, constraints and their blocks): see differences.jl.
const CT_SAME = [
    # traits and types
    :TimeDependence,
    :Autonomous,
    :NonAutonomous,
    :AbstractDefinition,
    :EmptyDefinition,
    :AbstractModel,
    :Model,
    :PreModel,
    # arguments
    :name,
    :components,
    :dimension,
    :state,
    :control,
    :variable,
    :state_name,
    :state_components,
    :state_dimension,
    :control_name,
    :control_components,
    :control_dimension,
    :variable_name,
    :variable_components,
    :variable_dimension,
    # times
    :times,
    :time_name,
    :initial_time_name,
    :final_time_name,
    :initial_time,
    :final_time,
    :has_fixed_initial_time,
    :has_free_initial_time,
    :has_fixed_final_time,
    :has_free_final_time,
    # objective and dynamics
    :objective,
    :criterion,
    :mayer,
    :lagrange,
    :has_mayer_cost,
    :has_lagrange_cost,
    :dynamics,
    # constraints
    :constraints,
    :constraint,
    :path_constraints_nl,
    :boundary_constraints_nl,
    :state_constraints_box,
    :control_constraints_box,
    :variable_constraints_box,
    :dim_path_constraints_nl,
    :dim_boundary_constraints_nl,
    :dim_state_constraints_box,
    :dim_control_constraints_box,
    :dim_variable_constraints_box,
    # predicates and definition
    :is_autonomous,
    :is_nonautonomous,
    :has_variable,
    :has_control,
    :is_control_free,
    :definition,
    :has_abstract_definition,
    # setters and build
    :state!,
    :control!,
    :variable!,
    :time!,
    :dynamics!,
    :objective!,
    :constraint!,
    :definition!,
    :time_dependence!,
    :build,
]

# Another name, or a combination of names: CTModels name => names of OCM that give it.
const CT_RENAMED = [
    :AbstractStateModel => [:AbstractArgument],
    :StateModel => [:StateArgument],
    :AbstractControlModel => [:AbstractArgument],
    :ControlModel => [:ControlArgument],
    :EmptyControlModel => [:ControlFree],        # the argument itself is `nothing`
    :AbstractVariableModel => [:AbstractArgument],
    :VariableModel => [:VariableArgument],
    :EmptyVariableModel => [:NoVariable],        # the argument itself is `nothing`
    :AbstractTimeModel => [:AbstractTimePoint],
    :FixedTimeModel => [:FixedTime],
    :FreeTimeModel => [:FreeTime],
    :AbstractTimesModel => [:TimeRegistry],
    :TimesModel => [:TimeRegistry],
    :AbstractObjectiveModel => [:ObjectiveFunction, :AbstractObjectiveTerm],
    :MayerObjectiveModel => [:ObjectiveFunction, :MayerTerm],
    :LagrangeObjectiveModel => [:ObjectiveFunction, :LagrangeTerm],
    :BolzaObjectiveModel => [:ObjectiveFunction, :MayerTerm, :LagrangeTerm],
    :AbstractConstraintsModel => [:AbstractConstraintBlock],
    :ConstraintsModel => [:BoxBlock, :NonlinearBlock],
    :Definition => [:ExpressionDefinition],
    :expression => [:definition, :ExpressionDefinition],   # the field `expr`, if any
    :index => [:time_index, :initial_time_index, :final_time_index],
    :initial => [:initial_point],
    :final => [:final_point],
    :is_initial_time_fixed => [:has_fixed_initial_time],
    :is_initial_time_free => [:has_free_initial_time],
    :is_final_time_fixed => [:has_fixed_final_time],
    :is_final_time_free => [:has_free_final_time],
    :is_mayer_cost_defined => [:has_mayer_cost],
    :is_lagrange_cost_defined => [:has_lagrange_cost],
    :is_variable => [:has_variable],
    :is_nonvariable => [:has_variable],
    :is_abstractly_defined => [:has_abstract_definition],
    :isempty_constraints => [:constraints],      # isempty(constraints(ocp))
    :constraint_rows => [:constraint, :constraint_block, :rows, :component_indices],
    :build_model => [:build],
    :append_box_constraints! => [:assemble],
]

# Not in OCM: CTModels name => reason.
const CT_ABSENT = [
    # aliases of Julia types, without a role of their own
    :Dimension => "alias of Int",
    :ctNumber => "alias of Real",
    :Time => "alias of Real",
    :ctVector => "alias of AbstractVector{<:Real}",
    :Times => "alias of AbstractVector{<:Real}",
    :ConstraintsDictType => "type of an internal field",
    # a description of a problem holds no solution
    :TimesDisc => "solution",
    :StateModelSolution => "solution",
    :ControlModelSolution => "solution",
    :VariableModelSolution => "solution",
    :value => "solution",
    :interpolation => "solution",
    :costate => "solution",
    :time_grid => "solution",
    # nothing about solving (PLAN.md, strong rule 2)
    :get_build_examodel => "solving",
    # computed from the getters by the packages that need them
    :hamiltonian => "necessary conditions",
    :pseudo_hamiltonian => "necessary conditions",
]
