"""
The quantum models: their type, its construction, and the getters of the sites, the state, the
initial value, the operators and the Hamiltonian.
"""
module QuantumModels

using DocStringExtensions: TYPEDEF, TYPEDFIELDS
using LinearAlgebra: I
using OrderedCollections: OrderedDict
using ..Basics
using ..Operators: _embed
using ..Arguments
using ..Times
using ..Objective
using ..Schrodinger
using ..Schrodinger: SchrodingerFunction, WrittenCoefficient, constant_type, resolved_terms
using ..Functionals
using ..PreModels
using ..Editing: Editing
using ..Constraints
using ..Models
using ..Models: Callback, number_type, term_or_throw, constraint_value
using ..Models:
    Models,
    collect_callbacks,
    has_time,
    compared_parts,
    constraint_function,
    control_dependence,
    dynamics_parts,
    freeze,
    own_parts,
    parameter_dependence,
    time_dependence,
    variable_dependence
using ..QuantumConstraints
using ..QuantumConstraints: in_place
using ..QuantumSetters
using ..QuantumSetters:
    OperatorTable,
    _find_terms,
    _positions,
    coefficient_arguments,
    copy_operators,
    declared_initial_state,
    operator_sources

export quModel, input_cost, has_input_cost
export site_dimensions, site_count, state_count, state_shape, initial_state
export hamiltonian_terms, hamiltonian_term, hamiltonian_coefficients, locality, operators
export hamiltonian_matrix

"""
$(TYPEDEF)

Immutable description of an optimal control problem on a closed quantum system, built by
`build` from a `PreModel` whose state is a quantum one. It is read with the getters of a
`Model`, except those on the components of a real state, and with getters of its own. As for
a `Model`, the type parameters are not part of the API. The lowercase prefix `qu` is kept for
consistency with quOC.jl.

$(TYPEDFIELDS)
"""
struct quModel{
    TD<:TimeDependence,
    CD<:ControlDependence,
    VD<:VariableDependence,
    PD<:ParameterDependence,
    TI<:TimeRegistry,
    S<:QuantumState,
    C<:Union{Nothing,ControlArgument},
    V<:Union{Nothing,VariableArgument},
    E<:Union{Nothing,FixedInitialState},
    T<:AbstractFloat,
    D<:SchrodingerFunction,
    O<:ObjectiveFunction,
    CS<:NamedTuple,
    DEF<:AbstractDefinition,
    EX<:NamedTuple,
} <: AbstractModel
    "time"
    time::TimeArgument
    "time points"
    times::TI
    "state"
    state::S
    "control (`nothing` when absent)"
    control::C
    "variable (`nothing` when absent)"
    variable::V
    "extension arguments (after `v`), by key, in order of declaration"
    extensions::EX
    "initial value of the state (`nothing` for the default one)"
    initial_state::E
    "operators, by name"
    operators::OrderedDict{Symbol,Any}
    "declared terms of the Hamiltonian, kept for reopening"
    dynamics_declaration::SchrodingerDynamics
    "terms of the Hamiltonian"
    terms::Vector{HamiltonianTerm{T}}
    "in-place dynamics, which holds the coefficients"
    dynamics::D
    "objective"
    objective::O
    "constraint blocks, by kind"
    constraints::CS
    "constraint declarations, by label, kept for reopening"
    constraint_declarations::OrderedDict{Symbol,Any}
    "labels given by default, not by the user"
    default_labels::Set{Symbol}
    "time dependence declared (`nothing` when it is inferred), kept for reopening"
    declared_time_dependence::Union{Nothing,Type{<:TimeDependence}}
    "abstract definition"
    definition::DEF
end

# the Hamiltonian and the initial state depend neither on the bounds nor on the times
Editing.has_plain_fields(::quModel) = true

Models.time_dependence(::quModel{TD}) where {TD} = TD
Models.control_dependence(::quModel{TD,CD}) where {TD,CD} = CD
Models.variable_dependence(::quModel{TD,CD,VD}) where {TD,CD,VD} = VD
Models.parameter_dependence(::quModel{TD,CD,VD,PD}) where {TD,CD,VD,PD} = PD

Models.time_dependence(::Type{<:quModel{TD}}) where {TD} = TD
Models.control_dependence(::Type{<:quModel{TD,CD}}) where {TD,CD} = CD
Models.variable_dependence(::Type{<:quModel{TD,CD,VD}}) where {TD,CD,VD} = VD
Models.parameter_dependence(::Type{<:quModel{TD,CD,VD,PD}}) where {TD,CD,VD,PD} = PD

# ---------------------------------------------------------------------------------------
# Build
# ---------------------------------------------------------------------------------------

function Models.collect_callbacks(d::SchrodingerDynamics)
    fs = (_written(t) for t in d.terms if !(t.coefficient isa Number))
    return Callback[Callback(f, true, false) for f in fs]
end
_written(t) = isnothing(t.text) ? t.coefficient : WrittenCoefficient(t.coefficient, t.text)
function Models.collect_callbacks(@nospecialize(t::InputCostTerm))
    return Callback[Callback(t.l, true, false)]
end
function Models.collect_callbacks(@nospecialize(d::PointDeclaration))
    return Callback[Callback(d.f, false, false)]
end
Models.has_time(::StaticConstraint) = false

function Models.freeze(state::QuantumState, pre, (TD, CD, VD, PD), ext, blocks, def)
    decl = copy(pre.dynamics::SchrodingerDynamics)
    # what a function uses when it is not given
    everything = coefficient_arguments(pre)
    TD === Autonomous || push!(everything, :time)
    ts = resolved_terms(decl, everything)
    dyn = SchrodingerFunction(ts, state)
    E0 = declared_initial_state(pre)
    E0 = isnothing(E0) ? nothing : copy(E0)
    TI, S, C, V = typeof(pre.times),
    typeof(state), typeof(pre.control),
    typeof(pre.variable)
    E, T, D, O = typeof(E0),
    real(eltype(first(ts).matrix)), typeof(dyn),
    typeof(pre.objective)
    CS, DEF = typeof(blocks), typeof(def)
    return quModel{TD,CD,VD,PD,TI,S,C,V,E,T,D,O,CS,DEF,typeof(ext)}(
        pre.time,
        pre.times,
        state,
        pre.control,
        pre.variable,
        ext,
        E0,
        copy_operators(operator_sources(pre)),
        decl,
        ts,
        dyn,
        pre.objective,
        blocks,
        PreModels.copy_declarations(pre.constraints),
        copy(pre.default_labels),
        pre.time_dependence,
        def,
    )
end

function Models.own_parts(qu::quModel)
    E, ops = qu.initial_state, qu.operators
    return (;
        (isnothing(E) ? (;) : (; initial_state=E))...,
        (isempty(ops) ? (;) : (; operators=OperatorTable(ops)))...,
    )
end

# the identity is the default for a propagator, and can also be given as a matrix; it is not formed
function Models.compared_parts(qu::quModel)
    E = something(qu.initial_state, FixedInitialState(I))
    same = state_shape(qu) === :propagator && _is_identity(E.value)
    return (same ? FixedInitialState(I) : E, OperatorTable(qu.operators))
end
_is_identity(E) = true
_is_identity(E::Array) = all(k -> E[k] == (k[1] == k[2]), CartesianIndices(E))

function Models.constraint_function(
    ::PointConstraint, d::PointDeclaration, ocp::AbstractModel
)
    return constraint_value(in_place(d.f), d, ocp)
end

# ---------------------------------------------------------------------------------------
# Getters of a `Model` that do not apply
# ---------------------------------------------------------------------------------------

function Models.dynamics_parts(::quModel)
    return _not_quantum(
        "dynamics_parts", "read the terms of the Hamiltonian with hamiltonian_terms"
    )
end
@noinline function _not_quantum(getter, suggestion)
    return throw(
        PreconditionError(
            "$getter does not apply to a quantum model"; suggestion, context=getter
        ),
    )
end

# ---------------------------------------------------------------------------------------
# Getters
# ---------------------------------------------------------------------------------------

"Whether the cost has an integral without the state, `l(t, u, v)`."
has_input_cost(ocp::AbstractModel) = has_term(ocp.objective, InputCostTerm)
"The integrand `l(t, u, v)` of the integral cost without the state."
function input_cost(ocp::AbstractModel)
    return term_or_throw(find_term(ocp.objective, InputCostTerm), "input").l
end

"The dimensions of the sites, a vector. For a pre-model without quantum state, `nothing`."
site_dimensions(qu::quModel) = copy(qu.state.dims)
"The number of sites."
site_count(qu::quModel) = length(qu.state.dims)
"The number of columns of the state, 1 for a vector."
state_count(qu::quModel) = qu.state.columns
"""
The shape of the state: `:propagator` (a square matrix), `:state` (a vector) or `:states` (a
matrix, with `state_count(qu)` columns). `quantum_state!` accepts it, with
`count=state_count(qu)`.
"""
state_shape(qu::quModel) = _shape(qu.state)
_shape(::QuantumState{S}) where {S} = S

"The initial value of the state, an array with the size of the state (a copy)."
initial_state(qu::quModel) = initial_value(qu.initial_state, qu.state)

"""
The terms of the Hamiltonian, a vector of `HamiltonianTerm` in order of declaration, with the
fields `sites`, `matrix`, `coefficient`, `uses` and `label`. They are the model's own, and must
not be mutated. See `is_drift` and `is_constant`.
"""
hamiltonian_terms(qu::quModel) = qu.terms

"""
The term `label` of the Hamiltonian. For the label given with a local operator that has several
parts, a vector, the terms it gave.
"""
function hamiltonian_term(qu::quModel, label::Union{Symbol,AbstractString})
    ks = _find_terms(qu.dynamics_declaration, Symbol(label), "hamiltonian_term")
    return qu.terms[ks]
end

"""
The coefficients of the Hamiltonian as one function, `a!(a, t, u, v)`, which writes them into
`a`, in the order of `hamiltonian_terms(qu)`. The extension arguments come last. It does not
allocate, and can be called from several threads.
"""
hamiltonian_coefficients(qu::quModel) = qu.dynamics.coefficients

"The largest number of sites of a term of the Hamiltonian."
locality(qu::quModel) = maximum(t -> length(t.sites), qu.terms)

"""
The operators declared, a dictionary in order of declaration: for each name, a matrix or a
function of the dimension of a site (a copy).
"""
operators(qu::quModel) = copy_operators(qu.operators)

"""
    hamiltonian_matrix(qu, t, u, v)

The full matrix of the Hamiltonian, in the order `kron(site 1, site 2, …)`; the extension
arguments come last. For tests and small cases: its size is that of the whole space.
"""
function hamiltonian_matrix(qu::quModel, args::Vararg{Any,N}) where {N}
    a! = hamiltonian_coefficients(qu)
    R = float(promote_type(constant_type(a!), map(number_type, args)...))
    a = Vector{R}(undef, length(qu.terms))
    a!(a, args...)
    return _matrix(qu.terms, a, qu.state.dims)
end
function _matrix(terms::Vector{HamiltonianTerm{T}}, a::Vector{R}, dims) where {T,R}
    n = prod(dims)
    all_sites = collect(1:length(dims))
    H = zeros(Complex{promote_type(T, R)}, n, n)
    for (t, c) in zip(terms, a)
        H .+= c .* _embed(t.matrix, t.sites, all_sites, dims)
    end
    return H
end

# ---------------------------------------------------------------------------------------
# Reading a pre-model: `nothing` for what is not declared
# ---------------------------------------------------------------------------------------

_quantum(f, pre::PreModel) = (a=pre.state; a isa QuantumState ? f(a) : nothing)
site_dimensions(pre::PreModel) = _quantum(a -> copy(a.dims), pre)
site_count(pre::PreModel) = _quantum(a -> length(a.dims), pre)
state_count(pre::PreModel) = _quantum(a -> a.columns, pre)
state_shape(pre::PreModel) = _quantum(_shape, pre)
"""
The initial value declared, or `nothing`; the default one is not given. The identity declared
for a state that is no longer a propagator, which `build` refuses, is returned as `I`.
"""
function initial_state(pre::PreModel)
    E, a = declared_initial_state(pre), pre.state
    isnothing(E) && return nothing
    V = E.value
    V isa Array && return copy(V)
    return a isa QuantumState{:propagator} ? initial_value(E, a) : V
end
operators(pre::PreModel) = copy_operators(operator_sources(pre))
"""
A copy of the terms declared. In a term given without `uses`, the field `uses` is `nothing`: it
is resolved by `build`.
"""
function hamiltonian_terms(pre::PreModel)
    d = pre.dynamics
    return d isa SchrodingerDynamics ? copy(d).terms : HamiltonianTerm[]
end
hamiltonian_term(::Union{quModel,PreModel}, label) = _not_a_label(label)
function _not_a_label(label)
    return throw(
        IncorrectArgument(
            "a term is given by its label, got $(repr(label))";
            suggestion="write hamiltonian_terms(qu)[k] for the term k",
            context="hamiltonian_term",
        ),
    )
end
"""
A copy of the term `label` declared, or `nothing`; a vector for the label of several terms, as
for a model.
"""
function hamiltonian_term(pre::PreModel, label::Union{Symbol,AbstractString})
    ts = hamiltonian_terms(pre)
    ks = _positions(ts, Symbol(label))
    return isnothing(ks) ? nothing : ts[ks]
end

end # module
