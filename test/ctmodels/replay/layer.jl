# CTModels' names and call forms, translated to OCM. Only names, orders of
# arguments and forms of results are translated: no check and no computation is added.
using OptimalControlModels: OptimalControlModels
const O = OptimalControlModels
module Plots end
module JLD2 end
module JSON end
module CTBase
using Main: O
module Exceptions
    using Main: O
    const IncorrectArgument, PreconditionError = O.IncorrectArgument, O.PreconditionError
end
module Traits
    using Main: O
    const WithControl, ControlFree = O.WithControl, O.ControlFree
    const Autonomous, NonAutonomous = O.Autonomous, O.NonAutonomous
    control_dependence(x) = typeof(O.control_dependence(x))
    time_dependence(x) = typeof(O.time_dependence(x))
end
ctindices(i) = O.Arguments.subscript(i)
end
module CTModels
using Main: O
module Solutions end
module Init end
module Serialization end
module Components
    using Main: O
    const Dimension = Int
    const AbstractStateModel = O.AbstractArgument
    const AbstractControlModel, AbstractVariableModel = O.AbstractArgument,
    O.AbstractArgument
    const StateModel, ControlModel, VariableModel = O.StateArgument,
    O.ControlArgument,
    O.VariableArgument
    const EmptyControlModel, EmptyVariableModel = Nothing, Nothing
    const AbstractTimeModel = O.AbstractTimePoint
    const FixedTimeModel, FreeTimeModel = O.FixedTime, O.FreeTime
    O.FixedTime(t::Real, n::String) = O.FixedTime(n, t)
    O.FreeTime(i::Int, n::String) = O.FreeTime(n, i)
    struct TimesModel          # OCM keeps the name of the time in its own argument
        reg::O.TimeRegistry
        time_name::String
    end
    renamed(p::O.FixedTime, n) = O.FixedTime(n, p.value)       # the points of OCM are named t0, tf
    renamed(p::O.FreeTime, n) = O.FreeTime(n, p.index)
    function TimesModel(a::O.AbstractTimePoint, b::O.AbstractTimePoint, n::String)
        return TimesModel(O.TimeRegistry(renamed(a, "t0"), renamed(b, "tf")), n)
    end
    const MayerObjectiveModel{F} = O.ObjectiveFunction{Tuple{O.MayerTerm{F}}}
    const LagrangeObjectiveModel{F} = O.ObjectiveFunction{Tuple{O.LagrangeTerm{F}}}
    const BolzaObjectiveModel{F,G} = O.ObjectiveFunction{
        Tuple{O.MayerTerm{F},O.LagrangeTerm{G}}
    }
    struct ConstraintsModel    # the constraints of a model of OCM
        model::Union{Nothing,O.Model}
    end
    ConstraintsModel(::Tuple{}...) = ConstraintsModel(nothing)
    function (::Type{MayerObjectiveModel})(f::Function, c::Symbol)
        return O.ObjectiveFunction(c, (O.MayerTerm(f),))
    end
    function (::Type{LagrangeObjectiveModel})(f::Function, c::Symbol)
        return O.ObjectiveFunction(c, (O.LagrangeTerm(f),))
    end
    function (::Type{BolzaObjectiveModel})(f::Function, g::Function, c::Symbol)
        return O.ObjectiveFunction(c, (O.MayerTerm(f), O.LagrangeTerm(g)))
    end
    const AbstractDefinition, EmptyDefinition = O.AbstractDefinition, O.EmptyDefinition
    struct Definition <: AbstractDefinition     # an expression, as CTModels keeps it
        expr::Expr
    end
    Base.copy(d::Definition) = Definition(deepcopy(d.expr))
    Base.:(==)(a::Definition, b::Definition) = a.expr == b.expr
    Base.hash(d::Definition, h::UInt) = hash(d.expr, hash(:Definition, h))
    O.expression(d::Definition) = deepcopy(d.expr)
    O.Display.definition_text(d::Definition) = string(d.expr)
    const Autonomous, NonAutonomous = O.Autonomous, O.NonAutonomous
    name(x) = O.name(x)
    name(::Nothing) = ""
    components(x) = O.components(x) isa Tuple ? collect(O.components(x)) : O.components(x)
    components(::Nothing) = String[]
    dimension(x) = O.dimension(x)
    dimension(::Nothing) = 0
    index(p) = O.time_index(p)
    Base.time(p::O.FixedTime) = O.time_value(p, nothing)
    Base.time(p::O.FreeTime, v) = O.time_value(p, v)
    initial(t::TimesModel) = O.initial_point(t.reg)
    final(t::TimesModel) = O.final_point(t.reg)
    time_name(t::TimesModel) = t.time_name
    initial_time_name(t::TimesModel) = O.name(initial(t))
    final_time_name(t::TimesModel) = O.name(final(t))
    initial_time(t::TimesModel, v=nothing) = O.time_value(initial(t), v)
    final_time(t::TimesModel, v=nothing) = O.time_value(final(t), v)
    has_fixed_initial_time(t::TimesModel) = O.is_fixed(initial(t))
    has_free_initial_time(t::TimesModel) = O.is_free(initial(t))
    has_fixed_final_time(t::TimesModel) = O.is_fixed(final(t))
    has_free_final_time(t::TimesModel) = O.is_free(final(t))
    criterion(o::O.ObjectiveFunction) = O.criterion(o)
    mayer(o::O.ObjectiveFunction) = O.find_term(o, O.MayerTerm).g
    lagrange(o::O.ObjectiveFunction) = O.find_term(o, O.LagrangeTerm).f0
    has_mayer_cost(o::O.ObjectiveFunction) = O.has_term(o, O.MayerTerm)
    has_lagrange_cost(o::O.ObjectiveFunction) = O.has_term(o, O.LagrangeTerm)
    for f in (
        :time_name,
        :initial_time_name,
        :final_time_name,
        :criterion,
        :mayer,
        :lagrange,
        :has_mayer_cost,
        :has_lagrange_cost,
        :has_fixed_initial_time,
        :has_free_initial_time,
        :has_fixed_final_time,
        :has_free_final_time,
        :initial_time,
        :final_time,
    )
        @eval $f(m::O.AbstractModel, a...) = O.$f(m, a...)
    end
    const is_initial_time_fixed, is_initial_time_free = has_fixed_initial_time,
    has_free_initial_time
    const is_final_time_fixed, is_final_time_free = has_fixed_final_time,
    has_free_final_time
    const is_mayer_cost_defined, is_lagrange_cost_defined = has_mayer_cost,
    has_lagrange_cost
    expression(x) = O.expression(x)
    # blocks as tuples: (lb, f, ub, labels), and (lb, components, ub, labels, aliases)
    function nl(b)
        return (
            O.lower_bounds(b),
            O.block_function(b),
            O.upper_bounds(b),
            first.(O.row_labels(b)),
        )
    end
    function box(b)
        return (
            O.lower_bounds(b),
            O.component_indices(b),
            O.upper_bounds(b),
            first.(O.row_labels(b)),
            O.row_labels(b),
        )
    end
    for (f, g) in (
        (:path_constraints_nl, :nl),
        (:boundary_constraints_nl, :nl),
        (:state_constraints_box, :box),
        (:control_constraints_box, :box),
        (:variable_constraints_box, :box),
    )
        d = Symbol(:dim_, f)
        @eval $f(m::O.Model) = $g(O.$f(m))
        @eval $d(m::O.Model) = O.$d(m)
        @eval $f(c::ConstraintsModel) = $f(c.model)
        @eval $d(c::ConstraintsModel) = $d(c.model)
    end
end
module Models
    using Main: O
    using ..Components
    const AbstractModel, Model = O.AbstractModel, O.Model
    for f in (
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
        :dynamics,
        :objective,
        :definition,
        :has_abstract_definition,
        :has_control,
        :has_variable,
        :is_control_free,
        :is_autonomous,
        :is_nonautonomous,
        :constraint_rows,
    )
        @eval $f(m::O.Model, a...) = O.$f(m, a...)
    end
    times(m) = Components.TimesModel(O.times(m), O.time_name(m))
    const is_variable, is_abstractly_defined = has_variable, has_abstract_definition
    is_nonvariable(m) = !O.has_variable(m)
    const path_constraints_nl, boundary_constraints_nl = Components.path_constraints_nl,
    Components.boundary_constraints_nl
    const state_constraints_box, control_constraints_box = Components.state_constraints_box,
    Components.control_constraints_box
    const variable_constraints_box = Components.variable_constraints_box
    scal(v) = length(v) == 1 ? v[1] : v
    function constraint(m::O.Model, l::Symbol)
        lb, ub = O.constraint_bounds(m, l)
        return (O.constraint_rows(m, l)[1], O.constraint_function(m, l), scal(lb), scal(ub))
    end
end
module Building
    using Main: O
    using ..Components, ..Models
    struct PreModel            # the fields read by the tests
        pre::O.PreModel
    end
    PreModel() = PreModel(O.PreModel())
    raw(p::PreModel) = getfield(p, :pre)
    function Base.getproperty(p::PreModel, s::Symbol)
        q = raw(p)
        s === :times && return if isnothing(q.times)
            nothing
        else
            Components.TimesModel(q.times, O.time_name(q))
        end
        s === :autonomous && return if isnothing(q.time_dependence)
            nothing
        else
            O.is_autonomous(q.time_dependence)
        end
        if s === :dynamics
            d = q.dynamics
            return if d isa O.FullDynamics
                d.f!
            elseif d isa O.PartialDynamics
                d.parts
            else
                d
            end
        end
        s === :constraints && return Dict(l => tuple4(d) for (l, d) in q.constraints)
        return getfield(q, s)
    end
    function tuple4(d)         # a declaration as the tuple of CTModels
        k = O.kind_symbol(O.declaration_kind(d))
        return (k, d isa O.BoxDeclaration ? d.rg : d.f, d.lb, d.ub)
    end
    function Base.setproperty!(p::PreModel, s::Symbol, x)
        q = raw(p)
        if s === :times
            q.times, q.time = x.reg, O.TimeArgument(x.time_name)
        elseif s === :autonomous
            O.time_dependence!(q; autonomous=x, replace=true)
        elseif s === :dynamics
            O.dynamics!(q, x; replace=true)
        else
            setfield!(q, s, x)
        end
    end
    # the internal dictionary of constraints, with the dimensions given at each call
    mutable struct ConstraintsDict
        pre::Union{Nothing,O.PreModel}
    end
    Components.eval(:(ConstraintsDictType() = $ConstraintsDict(nothing)))
    function __constraint!(c::ConstraintsDict, kind, n, m, q; kw...)
        if isnothing(c.pre)
            c.pre = O.PreModel()
            O.state!(c.pre, n)
            m > 0 && O.control!(c.pre, m)
            q > 0 && O.variable!(c.pre, q)
        end
        return O.constraint!(c.pre, kind; kw...)
    end
    function build(c::ConstraintsDict)
        p = isnothing(c.pre) ? O.PreModel() : copy(c.pre)
        isnothing(c.pre) && O.state!(p, 1)
        O.time!(p; t0=0, tf=1)
        O.dynamics!(p, (r, a...) -> nothing)
        O.objective!(p; mayer=(a...) -> 0.0)
        O.time_dependence!(p; autonomous=true)
        return Components.ConstraintsModel(O.build(p))
    end
    # the internal constructor of a model
    function (::Type{O.Model{TD}})(
        ts, x, u, v, f, obj, c, def, ::Nothing
    ) where {TD<:O.TimeDependence}
        p = PreModel(isnothing(c.model) ? O.PreModel() : O.PreModel(c.model))
        p.times, p.state, p.control, p.variable, p.dynamics = ts, x, u, v, f
        p.objective, p.definition, p.autonomous = obj, def, TD === O.Autonomous
        return O.build(raw(p); warn=false)
    end
    function __build_dynamics_from_parts(parts)
        d = O.PartialDynamics([r => f for (r, f) in parts])
        return O.assemble_dynamics(d, maximum(last(r) for (r, _) in parts))
    end
    # the internal merge of boxes: done by `build`, on one declaration per row
    function _dedup_box_constraints!(inds, lbs, ubs, labels, aliases, what)
        p = O.PreModel()
        O.state!(p, maximum(inds; init=1))
        for (i, l, u, lab) in zip(inds, lbs, ubs, labels)
            O.constraint!(p, :state; rg=i, lb=l, ub=u, label=lab)
        end
        b = O.state_constraints_box(build(ConstraintsDict(p)).model)
        r = (
            O.component_indices(b),
            O.lower_bounds(b),
            O.upper_bounds(b),
            first.(O.row_labels(b)),
            O.row_labels(b),
        )
        foreach((x, y) -> append!(empty!(x), y), (inds, lbs, ubs, labels, aliases), r)
        return nothing
    end
    function __is_empty(p)
        return !any(
            s -> O.is_declared(raw(p), s),
            (
                :time,
                :state,
                :control,
                :variable,
                :dynamics,
                :objective,
                :definition,
                :time_dependence,
            ),
        )
    end
    default(f!, get, a...) = (p=O.PreModel(); f!(p, a...); O.name(get(p)))   # the default names
    __state_name() = default(O.state!, O.state, 1)
    __control_name() = default(O.control!, O.control, 1)
    __variable_name(q) = q == 0 ? "" : default(O.variable!, O.variable, q)
    __time_name() = (p=O.PreModel(); O.time!(p; t0=0, tf=1); O.time_name(p))
    function __criterion_type()
        return (
            p=O.PreModel();
            O.objective!(p; mayer=(a...) -> 0.0);
            O.criterion(O.objective(p))
        )
    end
    Base.show(io::IO, m::MIME"text/plain", p::PreModel) = show(io, m, raw(p))
    Base.deepcopy(p::PreModel) = PreModel(copy(raw(p)))
    for f in (
        :state!,
        :control!,
        :time!,
        :dynamics!,
        :objective!,
        :constraint!,
        :time_dependence!,
    )
        @eval $f(p::PreModel, a...; kw...) = O.$f(raw(p), a...; kw...)
    end
    definition!(p::PreModel, d; kw...) = O.definition!(raw(p), d; kw...)
    function definition!(p::PreModel, ex::Expr; kw...)
        return definition!(p, Main.CTModels.Components.Definition(ex); kw...)
    end
    variable!(p::PreModel, q::Int, a...) = q == 0 ? nothing : O.variable!(raw(p), q, a...)
    build(p::PreModel; kw...) = O.build(raw(p); kw...)
    for f in (:state_dimension, :control_dimension, :variable_dimension)
        @eval Models.$f(p::PreModel) = O.$f(raw(p))
    end
    __is_state_set(p) = O.is_declared(raw(p), :state)
    __is_times_set(p) = O.is_declared(raw(p), :time)
    __is_dynamics_set(p) = O.is_declared(raw(p), :dynamics)
    __is_objective_set(p) = O.is_declared(raw(p), :objective)
    __is_autonomous_set(p) = O.is_declared(raw(p), :time_dependence)
    __is_consistent(p) = isempty(O.validate(raw(p)))
    __is_control_empty(p::PreModel) = !O.is_declared(raw(p), :control)
    __is_control_empty(a) = isnothing(a)
    __is_variable_empty(p::PreModel) = !O.is_declared(raw(p), :variable)
    __is_variable_empty(a) = isnothing(a)
    __is_definition_empty(d) = d isa O.EmptyDefinition
    __is_definition_empty(p::PreModel) = !O.is_declared(raw(p), :definition)
    __collect_used_names(p) = first.(O.declared_names(raw(p)))
    function __has_name_conflict(p, n, what=nothing)
        return n in first.(O.declared_names(raw(p); except=what))
    end
    function __validate_name_uniqueness(p, n, c, what)     # the setter itself, on a copy
        q = copy(raw(p))
        f! = if what === :state
            O.state!
        elseif what === :control
            O.control!
        else
            O.variable!
        end
        return f!(q, length(c), n, c; replace=true)
    end
    __state_components(n, s) = O.default_components(s, n)
    __control_components(n, s) = O.default_components(s, n)
    __variable_components(n, s) = n == 0 ? String[] : O.default_components(s, n)
end
module Display end
end
