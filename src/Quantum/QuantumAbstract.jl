"""
Abstract syntax of the quantum problems: its statements are applied to a pre-model with the setters
of the functional API only, and recorded.
"""
module QuantumAbstract

using DocStringExtensions: TYPEDSIGNATURES
using LinearAlgebra: I, UniformScaling
using Unicode: Unicode
using ..Basics
using ..Arguments
using ..Arguments: subscript
using ..Times
using ..Times: renamed_points
using ..PreModels
using ..PreModels: check_once
using ..Schrodinger
using ..Schrodinger: identity_target
using ..Functionals
using ..QuantumSetters
using ..QuantumSetters: OperatorTable, declared_initial_state, operator_sources
using ..QuantumConstraints
using ..QuantumConstraints: check_path_target, with_time
using ..Syntax: Captured, Statement
using ..Syntax:
    Prepared,
    StateFinal,
    StateInitial,
    StateInterior,
    StateNow,
    free_names,
    statement_text,
    text,
    undotted
using ..QuantumSyntax
using ..Resolution:
    EndpointFunction,
    EndpointValue,
    NameTable,
    PathFunction,
    PathValue,
    ResolutionFailure,
    Resolved,
    constant,
    is_of_problem,
    lookup,
    meaning,
    reference,
    reference_length,
    resolve
using ..Resolution:
    call_reported, fail_resolution, names_of_problem, same_time, time_variable_name
using ..QuantumResolution
using ..QuantumResolution: ComplexParts, _numbered
using ..Hamiltonians
using ..Definitions: statement_records, current_item, statement_times, statements
using ..Definitions:
    Definitions, current_argument, symbols!, gives_interior_times, is_written
using ..Abstract:
    Declared,
    resolved_bound,
    check_derivatives,
    statement_constraint!,
    declare_statement!,
    resolved_formula,
    is_outside,
    split_sides
using ..Abstract:
    Abstract,
    apply_statement!,
    check_applied,
    check_constraint,
    described,
    endpoint_cost,
    equation!,
    integral_cost,
    missing_statement,
    name_times!,
    nonlinear_constraint!,
    order,
    removable,
    remove_name!,
    takes_time,
    used_times

# ---------------------------------------------------------------------------------------
# Declarations
# ---------------------------------------------------------------------------------------

Abstract.order(::Val{:quantum_state}) = :state
Abstract.order(::Val{:operators}) = :part

Abstract.described(::Val{:operator}, i) = "an operator"

function Abstract.missing_statement(::Val{:hamiltonian_term!})
    return "add `ψ̇(t) == -im * H * ψ(t)`, with the name of the state"
end
function Abstract.missing_statement(::Val{:initial_state!})
    return "add `ψ(t0) == …`, with the names of the state and of the initial time"
end

function Abstract.removable(::QuantumState)
    return "constraints, the control, the variable and the operators"
end
function Abstract.remove_name!(::Val{:operator}, pre::PreModel, n::Symbol, i::Int)
    i == 0 || fail_resolution(
        "`$n` cannot be removed";
        suggestion="an operator is removed by its name, without site",
    )
    return remove_operator!(pre, n)
end

function Abstract.apply_statement!(
    ::Val{:quantum_state}, pre::PreModel, s::Statement, tab::NameTable
)
    shape, ds... = s.parts
    k = if shape isa QuoteNode
        shape.value
    else
        x = constant(resolve(tab, shape), "the number of states")
        x isa Integer || fail_resolution(
            "the number of states `$(text(shape.expr))` is `$(repr(x))`"
        )
        x
    end
    dims = Int[]
    for c in ds
        d = constant(resolve(tab, c), "the dimension")
        ok =
            d isa Integer ||
            (d isa Union{Tuple,AbstractVector} && all(i -> i isa Integer, d))
        ok || fail_resolution(
            "the dimension `$(text(c.expr))` is `$(repr(d))`, not an integer nor a vector of integers",
        )
        append!(dims, d)
    end
    comps = isempty(s.components) ? nothing : string.(s.components)
    quantum_state!(pre, dims, k, s.name, comps; replace=s.replace)
    return Declared((:state,))
end

function Abstract.apply_statement!(
    ::Val{:operators}, pre::PreModel, s::Statement, tab::NameTable
)
    tab.state isa QuantumState || fail_resolution(
        "the word `$(s.name)` after an expression declares an operator, and the problem has no quantum state";
        suggestion="declare it, as in `ψ ∈ C², state`; for an alias, rename the word, or write `\$$(s.name)` for a value defined outside the block",
    )
    f = constant(resolve(tab, s.parts[1]), "the source of an operator")
    names = s.components
    operator!(pre, length(names) == 1 ? only(names) : names, f; replace=s.replace)
    return Declared((:operators, Tuple(names)))
end

# The terms, the costs and the constraints hold the matrices of the operators: when one changes,
# what is written with it must be written again in the same block.
function Abstract.check_applied(
    @nospecialize(a::QuantumState), pre::PreModel, s::Statement, tab::NameTable, items
)
    changed = if s.role === :operators && s.replace
        s.components
    elseif s.role === :remove
        [s.name]
    else
        return nothing
    end
    # not `statements(pre)`, where they are no longer
    for r in statement_records(pre.definition)
        (r.item[1] in (:dynamics, :objective, :constraint) && !(r.item in items)) ||
            continue
        current_item(pre, r.item) == r.made || continue
        # the bounds too, but not the label
        e = r.expanded
        read = free_names(e isa Expr && e.head === :tuple ? e.args[1] : e)
        for (n, m) in r.names
            (n in read && m isa Tuple && m[1] isa Tuple && m[1][1] === :operator) ||
                continue
            base = m[1][2] == 0 ? n : Symbol(_numbered(string(n))[1])
            (base in changed && meaning(tab, n) != m) || continue
            what, again = _written_with(Val(r.item[1]), tab, r.item)
            fail_resolution(
                "$what is written with the operator `$base`";
                suggestion="write $again again in the same block: $(_rewritten(tab, r.item))",
            )
        end
    end
    return nothing
end
_written_with(::Val{:dynamics}, tab, item) = "the Hamiltonian", "the equation"
_written_with(::Val{:objective}, tab, item) = "the cost", "it"
_written_with(::Val{:constraint}, tab, item) = "the constraint `$(item[2])`", "it"
function _rewritten(tab::NameTable, item)
    item[1] === :objective && return "`… → min, replace`"
    item[1] === :constraint && return "`…, $(item[2]), replace`"
    x, t = _state_name(tab), time_variable_name(tab)
    return "`$(Unicode.normalize("$x\u0307"))($t) == -im * H * $x($t), replace`"
end

function Abstract.used_times(
    @nospecialize(a::QuantumState), pre::PreModel, replaced::Set{Symbol}
)
    return String[
        d.time for (l, d) in pre.constraints if d isa PointDeclaration && !(l in replaced)
    ]
end

function Abstract.name_times!(@nospecialize(a::QuantumState), pre::PreModel, kept)
    reg = pre.times
    isnothing(reg) && return nothing
    tab, taken, names = NameTable(pre), copy(kept), Dict{String,String}()
    for nm in setdiff(used_times(a, pre, Set{Symbol}()), kept)
        haskey(reg.interior, Symbol(nm)) || continue        # `tf`, or not declared yet
        p = reg.interior[Symbol(nm)]
        names[nm] = instant_name(pre, tab, is_free(p) ? time_index(p) : nothing, taken)
        push!(taken, names[nm])
    end
    all(p -> p[1] == p[2], names) && return nothing
    pre.times = renamed_points(reg, names)
    for (l, d) in collect(pre.constraints)
        (d isa PointDeclaration && haskey(names, d.time)) || continue
        pre.constraints[l] = with_time(d, names[d.time])
    end
    return nothing
end

# --- equations -------------------------------------------------------------------------

# `im * U̇(t) == H * U(t)`
function Abstract.apply_statement!(
    ::Val{:unit_equation}, pre::PreModel, s::Statement, tab::NameTable
)
    tab.state isa QuantumState ||
        !isnothing(s.parts[1]) ||
        fail_resolution(
            "the factor `im` before a derivative is for the Schrödinger equation, and the state is real";
            suggestion="write `∂(x)(t) == …`, with the names of the state and of the time",
        )
    return equation!(tab.state, pre, s, tab)
end

function Abstract.equation!(
    @nospecialize(a::QuantumState), pre::PreModel, s::Statement, tab::NameTable
)
    form = length(s.parts) > 2 ? s.parts[3] : nothing
    d = isnothing(form) ? s.derivative : form.derivative
    if !isnothing(d) && !_is_name(tab, s.parts[1], d)
        ref = is_outside(tab, d.target) ? nothing : reference(tab, resolve(tab, d.target))
        (!isnothing(ref) && ref.what === :state) || fail_resolution(
            "the left-hand side is not the derivative of the state at the current time";
            suggestion=_equation(tab),
        )
        isnothing(ref.rg) || fail_resolution(
            "the Schrödinger equation is written for the whole state, not for some entries";
            suggestion=_equation(tab),
        )
        return _schrodinger!(pre, s, tab, form)
    end
    check_derivatives(tab, s.parts[1], s.parts[2])
    left, right = resolve(tab, s.parts[1]), resolve(tab, s.parts[2])
    # `I` is the identity in the initial value of the state
    for (x, y) in ((left, right), (right, left))
        ref = is_of_problem(x) ? reference(tab, x) : nothing
        (isnothing(ref) || ref.what !== :initial) && continue
        return _initial_state!(pre, s, tab, ref, y)
    end
    e, b = split_sides(tab, left, right, "==")
    ref = reference(tab, e)
    if !isnothing(ref) && ref.what in (:state, :final, :interior)
        φ = _is_undefined_identity(b) ? I : constant(b, "the value")
        return _target!(pre, s, tab, e, ref, φ)
    end
    v = resolved_bound(b, "the value")
    return statement_constraint!(pre, s, tab, e, v, v)
end

# `I`, when the user has no value with this name
function _is_undefined_identity(r::Resolved)
    return r.captured.expr === :I && :I in r.captured.undefined
end

# whether the derivative is a dotted name that is one of the problem, as `q̇` in `q̇(0) == 0`
function _is_name(tab, left, d)
    (d.dotted && !isnothing(left)) || return false
    x = d.target.sites[1].name
    return any(left.sites) do s
        return undotted(s.name) === x && !isnothing(lookup(tab, s.name))
    end
end

_state_name(tab::NameTable) = name(tab.state::QuantumState)
function _equation(tab::NameTable)
    x, t = _state_name(tab), time_variable_name(tab)
    return "write `$(Unicode.normalize("$x\u0307"))($t) == -im * H * $x($t)`"
end

function _schrodinger!(pre::PreModel, s::Statement, tab::NameTable, form)
    isnothing(s.label) || fail_resolution(
        "the dynamics cannot have a label"; suggestion="remove `$(s.label)`"
    )
    _check_form(s, tab, form)
    terms, undefined = hamiltonian_terms_of(pre, tab, form.hamiltonian)
    if s.replace
        while pre.dynamics isa SchrodingerDynamics
            remove_hamiltonian_term!(pre, last(pre.dynamics.terms).label)
        end
    else
        check_once(pre, :dynamics, false, "dynamics!")
    end
    uses = Set{Symbol}()
    for (k, t) in enumerate(terms)
        a = t.coefficient
        replace = s.replace && k == 1 && !isnothing(pre.dynamics)
        hamiltonian_term!(
            pre, t.sites, t.matrix, a; uses=a isa Number ? nothing : t.uses, replace
        )
        union!(uses, t.uses)
    end
    h = QuantumSyntax.expression(form.hamiltonian)
    return Declared((:dynamics,), [:f => h], uses, undefined)
end

# `-im * H * ψ(t)`, or `H * ψ(t)` when the factor `im` is on the left
function _check_form(s::Statement, tab::NameTable, form)
    e = s.parts[2].expr
    x = "$(_state_name(tab))($(time_variable_name(tab)))"
    e isa Expr &&
        e.head === :call &&
        e.args[1] in (:+, :-) &&
        length(e.args) > 2 &&
        fail_resolution(
            "the right-hand side of the Schrödinger equation is a product, not a sum";
            suggestion="gather the terms: `-im * (H₀ + H₁) * $x`",
        )
    isnothing(form) && fail_resolution(
        "the right-hand side is not that of the Schrödinger equation";
        suggestion=_equation(tab),
    )
    r = resolve(tab, form.last)
    (
        length(r.selectors) ≥ 1 && r.selectors[1] isa StateNow && isnothing(form.last.range)
    ) || fail_resolution("the last factor is not the state `$x`"; suggestion=_equation(tab))
    if isnothing(form.unit)
        _is_value(tab, form.first, -im) || _check_scaled(tab, form, e, x)
        _is_value(tab, form.first, -im) || fail_resolution(
            "the factor `-im` of the Schrödinger equation is missing";
            suggestion=_equation(tab),
        )
    else
        _is_value(tab, form.unit, im) || fail_resolution(
            "the factor of the derivative is not `im`";
            suggestion=_equation(tab) * ", with the real factors in `H`",
        )
    end
    isnothing(form.hamiltonian) &&
        fail_resolution("the Hamiltonian is missing"; suggestion=_equation(tab))
    return nothing
end

# `-im/ħ * H * ψ(t)`, or `-2π * im * H * ψ(t)`
function _check_scaled(tab, form, e, x)
    z = _value(tab, form.first)
    scaled = z isa Complex ? iszero(real(z)) && imag(z) < 0 : z isa Real && :im in e.args
    scaled && fail_resolution(
        "the first factor is `$(text(QuantumSyntax.expression(form.first)))`, not `-im`";
        suggestion="put the real factor in the Hamiltonian: `-im * (c*H) * $x`",
    )
    return nothing
end

# a factor that cannot be read is a part of the Hamiltonian
_is_value(tab, f, z) = _value(tab, f) == z
function _value(tab, f)
    return try
        factor_value(tab, f)
    catch err
        err isa ResolutionFailure || rethrow()
        nothing
    end
end

function _initial_state!(pre::PreModel, s::Statement, tab::NameTable, ref, value::Resolved)
    x, t0 = _state_name(tab), tab.ends[1]
    isnothing(ref.rg) || fail_resolution(
        "the initial state is given as a whole"; suggestion="write `$x($t0) == e`"
    )
    isnothing(s.label) || fail_resolution(
        "the initial state cannot have a label"; suggestion="remove `$(s.label)`"
    )
    E = value.captured.expr === :I ? I : constant(value, "the initial state")
    initial_state!(pre, E; replace=s.replace)
    return Declared((:initial_state,), Pair{Symbol,Any}[], Set([:initial]), Set{Symbol}())
end

# the state, or some of its entries, fixed at an instant or for all times
function _target!(pre::PreModel, s::Statement, tab::NameTable, e::Resolved, ref, φ)
    φ isa UniformScaling &&
        isnothing(ref.rg) &&
        (φ = identity_target(φ, tab.state, "target"))
    φ isa Union{Number,AbstractArray{<:Number}} ||
        fail_resolution("the value is a `$(typeof(φ))`, not an array of numbers")
    n = reference_length(ref)
    length(φ) == n || fail_resolution(
        "`$(text(resolved_formula(e)))` has $n entr$(n == 1 ? "y" : "ies"), and the value $(length(φ))",
    )
    kind, kw = if ref.what === :state
        z = vec(collect(φ))
        check_path_target(tab.state::QuantumState, ref.rg, z)
        b = [real(z); imag(z)]
        f = PathFunction(_complex(e), statement_text(s.source))
        :path, (; f, lb=b, ub=b)
    else
        :point, (; time=_instant_name!(pre, tab, e), rg=ref.rg, equals=φ)
    end
    label = declare_statement!(pre, s, kind, kw)
    return Declared((:constraint, label), [:f => resolved_formula(e)], e.uses, e.undefined)
end

function _complex(r::Resolved)
    c = r.captured
    f = ComplexParts(c.f)
    parts = Captured(c.expr, c.sites, c.thunks, f, c.literal, c.range, c.call, c.undefined)
    # without the state: the values are not checked to be real
    return Resolved(parts, r.selectors, r.uses, r.dims, r.undefined, r.interior, nothing)
end

# --- costs and constraints -------------------------------------------------------------

const _STATES = (:state, :initial, :final, :interior)

function Abstract.check_constraint(
    @nospecialize(a::QuantumState), s::Statement, e::Resolved, ref
)
    (s.role === :inequality && !isnothing(ref) && ref.what in _STATES) || return nothing
    x = text(resolved_formula(e))
    n = reference_length(ref)
    return fail_resolution(
        if n == 1
            "an entry of the state is complex, and has no order"
        else
            "the entries of the state are complex, and have no order"
        end;
        suggestion="write `$(n == 1 ? "abs2($x)" : "abs2.($x)") ≤ …`",
    )
end

const FUNCTIONALS = (
    gate_infidelity=(gate_infidelity, GateInfidelity),
    transfer_infidelity=(transfer_infidelity, TransferInfidelity),
    expectation=(expectation, Expectation),
)

# The functional that the expression is, when it reads the state at `instant` and its other
# arguments read nothing of the problem; otherwise `nothing`, and the expression is a function.
function _functional(tab::NameTable, r::Resolved, instants...)
    c = r.captured.call
    c isa FunctionalCall || return nothing
    sel = r.selectors[c.site]
    ref = _whole_state(sel)
    ref in instants || return nothing
    if c.name === :expectation
        # its own argument: the one of another `expectation` can be inside
        k = findfirst(s -> s.kind === :prepared, r.captured.sites)
        isnothing(k) ||
            r.captured.sites[k].arg != c.expr.args[1] ||
            !(r.selectors[k] isa Prepared) ||
            return r.selectors[k].value
    end
    isempty(names_of_problem(tab, c.expr)) || return nothing
    f, args, kws = call_reported(c.value, r.captured.expr)
    own, F = FUNCTIONALS[c.name]
    f === own || return nothing         # a function of the user with this name
    has_target = c.name !== :expectation
    given = map(args) do x
        return if has_target && x isa UniformScaling
            identity_target(x, tab.state, string(c.name))
        else
            x
        end
    end
    return F(given...; kws...)
end
_whole_state(::StateNow) = :state
_whole_state(::StateInitial) = :initial
_whole_state(::StateFinal) = :final
_whole_state(::StateInterior) = :interior
_whole_state(_) = :none

function Abstract.endpoint_cost(
    @nospecialize(a::QuantumState), tab::NameTable, r::Resolved, txt
)
    return something(_functional(tab, r, :final), EndpointValue(r, txt))
end
function Abstract.integral_cost(
    @nospecialize(a::QuantumState), tab::NameTable, r::Resolved, txt
)
    :state in r.uses || return :input, InputValue(r, txt)
    return :lagrange, something(_functional(tab, r, :state), PathValue(r, txt))
end

# `v*t ≤ 1` is a constraint on the variable for all times; `t ≤ 1` is on nothing
Abstract.takes_time(@nospecialize(a::QuantumState), e::Resolved) = :variable in e.uses

function Abstract.nonlinear_constraint!(
    @nospecialize(a::QuantumState), pre, s::Statement, tab::NameTable, e::Resolved, lb, ub
)
    txt = statement_text(s.source)
    uses = e.uses
    if :state in uses
        return :path, (; f=PathFunction(e, txt), lb, ub)
    elseif :control in uses || :time in uses
        return :input, (; f=InputFunction(e, txt), lb, ub)
    elseif isdisjoint(uses, _STATES)
        return :static, (; f=StaticFunction(e, txt), lb, ub)
    end
    if :interior in uses && !isdisjoint(uses, (:initial, :final))
        fail_resolution(
            "`$(text(resolved_formula(e)))` contains the state at several instants";
            suggestion="with an interior time, a constraint has one instant",
        )
    elseif uses == Set((:initial,))
        fail_resolution(
            "`$(text(resolved_formula(e)))` is constant: the state is known at the initial time";
            suggestion="remove the constraint, or write it at another time",
        )
    elseif :initial in uses
        return :boundary, (; f=EndpointFunction(e, txt), lb, ub)
    end
    f = something(_functional(tab, e, :final, :interior), PointFunction(e, txt))
    return :point, (; time=_instant_name!(pre, tab, e), f, lb, ub)
end

# The name of the instant at which the expression reads the state, declared when it is a new
# interior time.
function _instant_name!(pre::PreModel, tab::NameTable, e::Resolved)
    :interior in e.uses || return "tf"
    length(e.interior) == 1 || fail_resolution(
        "`$(text(resolved_formula(e)))` contains the state at several interior times";
        suggestion="a constraint has one instant",
    )
    t, i = only(e.interior)
    known = interior_points(pre.times::TimeRegistry)
    for p in known
        same = if isnothing(t)
            is_free(p) && time_index(p) == i
        else
            is_fixed(p) && same_time(p, t)
        end
        same && return name(p)
    end
    nm = instant_name(pre, tab, isnothing(t) ? i : nothing, String[name(p) for p in known])
    isnothing(t) ? time_point!(pre, nm; ind=i) : time_point!(pre, nm; t)
    return nm
end

# ---------------------------------------------------------------------------------------
# Records
# ---------------------------------------------------------------------------------------

Definitions.current_argument(::Val{:initial_state}, pre) = declared_initial_state(pre)
function Definitions.current_argument(::Val{:operators}, pre, names)
    ops = operator_sources(pre)
    all(n -> haskey(ops, n), names) || return nothing
    return Any[ops[n] for n in names]
end

# the rest is in a part
Definitions.symbols!(out, f::SchrodingerForm) = symbols!(out, f.derivative)

Definitions.is_written(::FixedInitialState, items) = (:initial_state,) in items
function Definitions.is_written(t::OperatorTable, items)
    named = Set{Symbol}(n for i in items if i[1] === :operators for n in i[2])
    return all(in(named), keys(t.sources))
end

"""
$(TYPEDSIGNATURES)

The name of a new interior time: that of the component `i` of the variable, or `t₁`, `t₂`, …
when `i` is `nothing` or the name is taken. These are not names of the problem.
"""
function instant_name(pre::PreModel, tab::NameTable, i, taken)
    if !isnothing(i)
        nm = String(components(pre.variable::VariableArgument)[i])
        nm in taken || nm in ("t0", "tf") || return nm
    end
    k = 1
    while true
        nm = string("t", subscript(k))
        nm in taken || !isnothing(lookup(tab, Symbol(nm))) || return nm
        k += 1
    end
end

# whether the block of the statements gives the same interior times, with the same names
function Definitions.gives_interior_times(::QuantumState, pre::PreModel)
    points = collect(Any, interior_points(pre.times::TimeRegistry))
    # a time declared or moved with a setter is not that of the statement
    all(p -> name(p) in statement_times(pre.definition), points) || return false
    tab, found = NameTable(pre), String[]
    live = Set{Any}(r.item for r in statements(pre))
    for (l, d) in pre.constraints
        (d isa PointDeclaration && (:constraint, l) in live) || continue
        (d.time == "tf" || d.time in found) && continue
        k = findfirst(p -> name(p) == d.time, points)
        isnothing(k) && return false
        i = is_free(points[k]) ? time_index(points[k]) : nothing
        instant_name(pre, tab, i, found) == d.time || return false
        push!(found, d.time)
    end
    return found == String[name(p) for p in points]
end

end # module
