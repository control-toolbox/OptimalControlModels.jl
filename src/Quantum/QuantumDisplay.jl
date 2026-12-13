"""
Text display of the quantum models, of their declarations and of their objects.
"""
module QuantumDisplay

using LinearAlgebra: UniformScaling, I
using ..Basics
using ..Arguments
using ..PreModels
using ..Schrodinger
using ..Schrodinger: Coefficients, SchrodingerFunction, _sites_text, initial_issues
using ..Functionals
using ..QuantumConstraints
using ..QuantumConstraints: FunctionalRow
using ..QuantumModels
using ..Hamiltonians: Coefficient
using ..QuantumSetters: OperatorTable, declared_initial_state, operator_sources
using ..Display:
    DisplayNames,
    argument_name,
    bounds_text,
    count_text,
    number_text,
    rows_text,
    superscript
using ..Display:
    Display,
    argument_line,
    component_strings,
    function_name,
    callback_text,
    declaration_text,
    dynamics_text,
    missing_setters,
    shape_arguments,
    show_math,
    shown_dynamics,
    state_lines,
    term_text,
    title

Display.title(::quModel) = "Quantum optimal control problem"
# what they use is known
Display.shown_dynamics(qu::quModel) = SchrodingerDynamics(qu.terms)

# the initial value of a propagator has a default
Display.missing_setters(::QuantumState{:propagator}, pre::PreModel) = String[]
function Display.missing_setters(::QuantumState, pre::PreModel)
    return is_declared(pre, :initial_state) ? String[] : ["initial_state!"]
end

Display.component_strings(::QuantumState) = String[]          # not used, and there can be many of them

function Display.shape_arguments(::InputShape, nm::DisplayNames)
    t = argument_name(nm, :time)
    args = is_autonomous(nm) ? String[] : String[t]      # as in path_arguments
    nm.has_control && push!(args, "$(argument_name(nm, :control))($t)")
    nm.has_variable && push!(args, argument_name(nm, :variable))
    append!(args, (timed ? "$e($t)" : e for (e, timed) in nm.extensions))
    return join(args, ", ")
end
function Display.shape_arguments(::StaticShape, nm::DisplayNames)
    args = nm.has_variable ? String[argument_name(nm, :variable)] : String[]
    return join(append!(args, first.(nm.extensions)), ", ")
end

Display.function_name(::InputConstraint) = "c"
Display.function_name(::StaticConstraint) = "h"

# a functional of the state, written `q`
_functional_text(F::AbstractFunctional, q) = "$(nameof(typeof(F)))($q)"
function _functional_text(F::GateInfidelity, q)
    return "gate infidelity of $q" * (F.phase === :free ? "" : " (fixed phase)")
end
_functional_text(::TransferInfidelity, q) = "transfer infidelity of $q"
_functional_text(::Expectation, q) = "expectation in $q"

# the function of a `:point` constraint; `others` are the arguments after the state
_point_text(f, q, others) = "d($(join([q; others], ", ")))"
_point_text(F::AbstractFunctional, q, others) = _functional_text(F, q)
_point_text(r::FunctionalRow, q, others) = _functional_text(r.functional, q)

_entries_text(::StateEntries{Nothing}, x) = x
_entries_text(s::StateEntries, x) = "$x[$(rows_text(s.rg))]"
_entries_text(s::StateEntries{<:Tuple}, x) = "$x[$(join(map(rows_text, s.rg), ", "))]"

function _point_text(s::StateEntries, q, others)
    return "real and imaginary parts of $(_entries_text(s, q))"
end
_target_text(s::StateEntries, x, t, d) = "$(_entries_text(s, x))($t) fixed ($d real rows)"

function Display.show_math(io::IO, ::PointConstraint, block::PointBlock, nm::DisplayNames)
    x = argument_name(nm, :state)
    others = filter!(!isempty, [shape_arguments(StaticShape(), nm)])
    labels = sort!(collect(keys(block.rows)); by=l -> first(block.rows[l]))
    w = maximum(length(":" * string(l)) for l in labels; init=0)
    for l in labels
        r, t, f = block.rows[l], block.times[l], block.functions[l]
        formula = get(nm.formulas, (:constraint, l), nothing)
        text = if f isa StateEntries && block.lb[r] == block.ub[r]
            if isnothing(formula)
                _target_text(f, x, t, length(r))
            else
                "$formula fixed ($(length(r)) real rows)"
            end
        elseif !isnothing(formula)
            bounds_text(block.lb[r], block.ub[r], formula)
        else
            bounds_text(block.lb[r], block.ub[r], _point_text(f, "$x($t)", others))
        end
        print(io, "\n      ", rpad(":" * string(l), w), "  ", text)
    end
    return nothing
end

Display.declaration_text(d::PointDeclaration) = _declared_point(d, "state")
function Display.declaration_text(d::PointDeclaration, nm::DisplayNames)
    return _declared_point(d, argument_name(nm, :state))
end
function _declared_point(d, x)
    isnothing(d.equals) || return _target_text(d.f, x, d.time, dimension(d))
    return bounds_text(d.lb, d.ub, _point_text(d.f, "$x($(d.time))", String[]))
end

# the set of the states, as in the abstract syntax
function _space(a::QuantumState)
    return join(("C" * (d == 1 ? "" : superscript(d)) for d in a.dims), " ⊗ ")
end
_set(a::QuantumState{:propagator}) = "L($(_space(a)))"
_set(a::QuantumState{:state}) = _space(a)
_set(a::QuantumState{:states}) = "($(_space(a)))^$(a.columns)"

function Display.argument_line(io, label, a::QuantumState, timed, t)
    print(io, "\n  ", rpad(label, 11), name(a), "($t) ∈ ", _set(a))
    isnothing(a.entries) || print(io, ", components ", join(a.entries, ", "))
    return nothing
end

# the initial value, also that of a propagator by default, and the names of the operators
function Display.state_lines(a::QuantumState, p, nm::DisplayNames)
    E, names = _declared(p)
    out = Pair{String,String}[]
    text = _initial_text(E, a)
    isnothing(text) ||
        push!(out, "initial" => "$(name(a))($(argument_name(nm, :initial_time))) $text")
    isempty(names) || push!(out, "operators" => join(names, ", "))
    return out
end
_declared(pre::PreModel) = (declared_initial_state(pre), keys(operator_sources(pre)))
_declared(qu::quModel) = (qu.initial_state, keys(qu.operators))

_initial_text(::Nothing, ::QuantumState{:propagator}) = "= identity"
_initial_text(::Nothing, ::QuantumState) = nothing
function _initial_text(E::FixedInitialState, a::QuantumState)
    isempty(initial_issues(E, a)) || return "does not fit the state"
    V = E.value
    (V isa UniformScaling || (V isa Matrix && V == I)) && return "= identity"
    i = V isa Vector ? findall(!iszero, V) : Int[]
    length(i) == 1 &&
        isone(V[only(i)]) &&
        return "= basis vector $(only(i)) of $(length(V))"
    return "fixed"
end

Display.callback_text(F::AbstractFunctional, x) = _functional_text(F, x)
function Display.term_text(::InputCostTerm, nm::DisplayNames)
    l = get(() -> "ℓ($(shape_arguments(InputShape(), nm)))", nm.formulas, :input)
    return "∫ $l d$(argument_name(nm, :time))"
end

function Display.dynamics_text(d::SchrodingerDynamics, nm::DisplayNames, n)
    x, t = argument_name(nm, :state), argument_name(nm, :time)
    k = count(is_drift, d.terms)
    s = "d$x/d$t = -i H $x, with $(count_text(length(d.terms), "term")) in H ($k drift)"
    n = length(d.terms)
    shown = first(d.terms, n > MAX_TERMS ? MAX_TERMS - 1 : n)
    w = maximum(h -> length(":$(h.label)"), shown; init=0)
    for h in shown
        c = _coefficient_text(h, nm)
        s *= "\n      $(rpad(":$(h.label)", w))  $c on $(_sites_text(h.sites))"
    end
    return n > MAX_TERMS ? s * "\n      … and $(n - length(shown)) more" : s
end

const MAX_TERMS = 12        # above, the list is cut

# A coefficient written in a statement is shown as long as the statement holds: its names are
# then those of the problem.
function _coefficient_text(h::HamiltonianTerm, nm::DisplayNames)
    a = h.coefficient
    a isa Real && return number_text(a)
    !isnothing(h.text) && haskey(nm.formulas, (:dynamics,)) && return string(h.text.product)
    isnothing(h.uses) && return "a($(shape_arguments(InputShape(), nm)))"
    # what it uses only
    t = argument_name(nm, :time)
    base = (:time, :control, :variable)
    args = map([filter(in(h.uses), base)...; sort!(collect(setdiff(h.uses, base)))]) do k
        x = argument_name(nm, k)
        return get(nm.timed, k, false) ? "$x($t)" : x
    end
    return "a($(join(args, ", ")))"
end

# ---------------------------------------------------------------------------------------
# Objects read on their own
# ---------------------------------------------------------------------------------------

Base.show(io::IO, ::InputCostTerm) = print(io, "InputCostTerm")
function Base.show(io::IO, t::OperatorTable)
    return print(io, "OperatorTable(", join(keys(t.sources), ", "), ")")
end

function Base.show(io::IO, F::GateInfidelity)
    print(io, "GateInfidelity(", join(size(F.target), " × "), ", ", F.phase, " phase)")
    return nothing
end
function Base.show(io::IO, F::TransferInfidelity)
    return print(io, "TransferInfidelity(", join(size(F.target), " × "), ")")
end
function Base.show(io::IO, F::Expectation)
    return print(io, "Expectation(", _operator_text(F.operator), ")")
end
_operator_text(P::Matrix) = join(size(P), " × ")
_operator_text(P) = string(P)
Base.show(io::IO, s::StateEntries) = print(io, "StateEntries(", _entries_text(s, "q"), ")")

function Base.show(io::IO, a::QuantumState)
    return print(io, "QuantumState(", name(a), " ∈ ", _set(a), ")")
end
function Base.show(io::IO, d::SchrodingerDynamics)
    print(io, "SchrodingerDynamics(", count_text(length(d.terms), "term"), ")")
    return nothing
end
function Base.show(io::IO, a::Coefficient)
    return print(io, "Coefficient(", count_text(length(a.factors), "factor"), ")")
end
function Base.show(io::IO, t::HamiltonianTerm)
    print(io, "HamiltonianTerm(:", t.label, ", on ", _sites_text(t.sites), ")")
    return nothing
end
function Base.show(io::IO, f::SchrodingerFunction)
    print(io, "SchrodingerFunction(", count_text(length(f.matrices), "term"), ")")
    return nothing
end
function Base.show(io::IO, c::Coefficients)
    k = sum(g -> length(g.indices), c.groups; init=0)
    print(io, "Coefficients(", count_text(k, "term"), ")")
    return nothing
end

end # module
