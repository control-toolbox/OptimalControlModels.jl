"""
Solutions of a model: the state, the control and the variable, the costate and the
multipliers of the constraints, the value of the cost, and the report of whoever produced
the solution, checked against the model and read with getters.
"""
module Solutions

using DocStringExtensions: TYPEDEF, TYPEDFIELDS, TYPEDSIGNATURES
using ..Basics:
    Basics,
    Issue,
    IncorrectArgument,
    PreconditionError,
    NotImplemented,
    InconsistentSolution,
    dimension,
    value_size
using ..Trajectories: Trajectories
using ..Trajectories:
    AbstractTrajectory,
    FunctionTrajectory,
    ConstantTrajectory,
    SampledTrajectory,
    SelectedTrajectory,
    Linear,
    PiecewiseConstant,
    with_domain,
    domain,
    time_grid,
    covers,
    to_complex,
    vector_size,
    _sampled,
    _sampled_parts
using ..Objective: Objective, criterion
using ..Constraints: Constraints
using ..Constraints:
    PathShape,
    EndpointShape,
    multiplier_shape,
    block_kind,
    kind_symbol,
    lower_bounds,
    upper_bounds,
    signature,
    AbstractBoxKind,
    BoxBlock,
    NonlinearBlock,
    StateBox,
    ControlBox,
    VariableBox,
    AbstractNonlinearKind,
    AbstractConstraintBlock,
    component_indices,
    rows,
    declaration_kind
using ..Constraints: AbstractShape
using ..Times: Times, find_point, time_value
using ..Dynamics: Stacked
using ..Editing: has_plain_bounds
using ..Arguments: is_complex
using ..Models: Models, AbstractModel

export AbstractSolution, Solution
export model, costate, costate_normalisation
export iterations, status, message, successful, infos
export constraints_violation, computed_violation
export has_multipliers, multipliers, multiplier

"""
$(TYPEDEF)

Abstract type of the solutions of a model. The getters, the display and
`TestKit.check_solution` apply to its subtypes, which have the fields of a `Solution`, or
add methods to the getters for those that they do not have.
"""
abstract type AbstractSolution end

"""
$(TYPEDEF)

A solution of a model, built by `Solution(ocp; …)`. Its fields are internal: it is read
with getters. Its type parameters are not part of the API.

$(TYPEDFIELDS)
"""
struct Solution{
    M<:AbstractModel,
    X<:AbstractTrajectory,
    U<:Union{Nothing,AbstractTrajectory},
    V,
    P<:Union{Nothing,AbstractTrajectory},
    L<:NamedTuple,
    T<:Real,
    O<:Real,
    C<:Union{Nothing,Real},
} <: AbstractSolution
    "the model"
    model::M
    "the state"
    state::X
    "the control (`nothing` when the model has none)"
    control::U
    "the variable (`nothing` when the model has none)"
    variable::V
    "the costate (`nothing` when not given)"
    costate::P
    "the multipliers of the constraints, keyed by kind"
    multipliers::L
    "the initial and final times"
    times::Tuple{T,T}
    "``p^0``"
    costate_normalisation::Int
    "the value of the cost, as reported"
    objective::O
    "the number of iterations, as reported (`nothing` when not given)"
    iterations::Union{Nothing,Int}
    "the status, as reported"
    status::Symbol
    "the message, as reported"
    message::String
    "whether the producer succeeded, as reported"
    successful::Bool
    "the violation of the constraints, as reported (`nothing` when not given)"
    constraints_violation::C
    "anything else the producer keeps"
    infos::Dict{Symbol,Any}
end

const _NOT_GIVEN = :__not_given__

"""
$(TYPEDSIGNATURES)

The solution of `ocp` given by its arguments, checked against the model: every problem
found is reported at once, in an `InconsistentSolution`.

- `state` (required), `control` (required when the model has a control, not accepted
  otherwise), `costate` (optional): an `AbstractTrajectory`, a function of the time, or
  a pair `(grid, values)`, which makes a `SampledTrajectory`, interpolated linearly for
  the state and the costate and piecewise constant for the control. The state and the
  costate have the shape of the state of the model: an array for a quantum model. The
  values are real; for a complex state, those of the state and of the costate are
  complex, and real ones are converted.
- `variable` (required when the model has a variable, not accepted otherwise): a number
  when its dimension is 1, a vector otherwise. Free initial and final times are read
  from it.
- `objective` (a number) and `successful` (a `Bool`), required; `status`
  (default `:unknown`), `message` (default `""`), `iterations` and
  `constraints_violation` (default `nothing`), `infos` (default empty), as reported.
- `multipliers`: those of the constraints, a `NamedTuple` keyed by kind, as
  `(path = t -> …, boundary = […])`, with one value per row of the block, non-negative for
  a row with one finite bound, signed for a row with two (see `multipliers`). `0` stands
  for a kind whose multipliers are all zero, and a kind left out has no multipliers.
- `costate_normalisation`: ``p^0``, `0` or of the sign of the criterion (`-1` for
  `:min`, `+1` for `:max`, the default).
"""
function Solution(
    ocp::AbstractModel;
    state::ST=_NOT_GIVEN,       # the types as parameters: the call is specialised on them
    control::CO=nothing,
    variable=nothing,
    costate::PT=nothing,
    multipliers=NamedTuple(),
    objective=_NOT_GIVEN,
    successful=_NOT_GIVEN,
    status=:unknown,
    message="",
    iterations=nothing,
    constraints_violation=nothing,
    costate_normalisation=nothing,
    infos=Dict{Symbol,Any}(),
) where {ST,CO,PT}
    issues = Issue[]
    issue(msg; suggestion=nothing) =
        push!(issues, Issue(msg; suggestion, context="Solution"))
    n = value_size(ocp.state)        # also the size of the costate
    m = Models.control_dimension(ocp)
    q = Models.variable_dimension(ocp)
    complex_state = is_complex(ocp.state)

    # report of the producer
    objective === _NOT_GIVEN &&
        issue("the value of the cost is missing"; suggestion="give objective = <number>")
    objective === _NOT_GIVEN ||
        objective isa Real ||
        issue("the value of the cost is not a real number")
    successful === _NOT_GIVEN && issue(
        "whether the producer succeeded is missing";
        suggestion="give successful = true or false",
    )
    successful === _NOT_GIVEN || successful isa Bool || issue("successful is not a Bool")
    status isa Symbol ||
        issue("the status is not a Symbol"; suggestion="got $(typeof(status))")
    message isa AbstractString ||
        issue("the message is not a string"; suggestion="got $(typeof(message))")
    iterations === nothing ||
        (iterations isa Integer && 0 ≤ iterations ≤ typemax(Int)) ||
        issue(
            "the number of iterations is not a non-negative integer (an Int)";
            suggestion="got $(repr(iterations))",
        )
    constraints_violation === nothing ||
        constraints_violation isa Real ||
        issue(
            "the reported violation is not a real number";
            suggestion="got $(typeof(constraints_violation))",
        )
    infos isa AbstractDict && all(k -> k isa Symbol, keys(infos)) || issue(
        "infos is not a dictionary keyed by symbols"; suggestion="got $(typeof(infos))"
    )

    # Variable, then the times. The dimensions are in the types of the model (but for the
    # state of a quantum model): given as `Val` below, they make the types of the
    # trajectories known to the compiler.
    v = _variable(variable, Val(q), issue)
    times = _times(ocp, v, issue)

    # trajectories
    state === _NOT_GIVEN && issue("the state is missing"; suggestion="give state = …")
    X = if state === _NOT_GIVEN
        nothing
    else
        _trajectory(state, Val(n), times, Linear(), "state", issue, Val(complex_state))
    end
    U = if m == 0
        control === nothing ||
            issue("the model has no control"; suggestion="do not give control")
        nothing
    else
        if control === nothing
            (issue("the control is missing"; suggestion="give control = …"); nothing)
        else
            _trajectory(
                control,
                Val(vector_size(m)),
                times,
                PiecewiseConstant(),
                "control",
                issue,
                Val(false),
            )
        end
    end
    P = if costate === nothing
        nothing
    else
        _trajectory(costate, Val(n), times, Linear(), "costate", issue, Val(complex_state))
    end

    # multipliers of the constraints, keyed by kind
    L = _multipliers(ocp, multipliers, times, issue)

    # p⁰
    s = criterion(ocp) === :max ? 1 : -1
    p0 = costate_normalisation === nothing ? s : costate_normalisation
    (p0 isa Real && (p0 == 0 || p0 == s)) || issue(
        "the costate normalisation p⁰ is not 0 or $s";
        suggestion="p⁰ has the sign of the criterion: $s for :$(criterion(ocp)), or 0 in " *
                   "the abnormal case; divide the costate and the multipliers by |p⁰| (got " *
                   "$(repr(p0)))",
    )

    isempty(issues) || throw(InconsistentSolution(issues))
    # no issue: what is needed is there
    return Solution(
        ocp,
        _present(X),
        m == 0 ? nothing : _present(U),
        q == 0 ? nothing : _present(v),
        costate === nothing ? nothing : _present(P),
        _by_kind(multipliers, L),
        times,
        Int(p0),
        objective,
        iterations === nothing ? nothing : Int(iterations),
        status,
        string(message),
        successful,
        constraints_violation,
        Dict{Symbol,Any}(infos),
    )
end

# a value that an issue would have reported if it were missing
_present(x) = x
_present(::Nothing) = throw(InconsistentSolution(Issue[]))

# the variable: nothing when the model has none, a number in dimension 1, a vector
function _variable(variable, ::Val{q}, issue) where {q}
    if q == 0
        variable === nothing ||
            issue("the model has no variable"; suggestion="do not give variable")
        return nothing
    end
    if variable === nothing
        issue("the variable is missing"; suggestion="give variable = …")
        return nothing
    end
    if q == 1
        variable isa Real && return variable
        issue(
            "the variable of dimension 1 is a number";
            suggestion="pass the number itself (DIM1), not $(typeof(variable))",
        )
        return nothing
    end
    if variable isa AbstractVector{<:Real} && length(variable) == q
        return collect(variable)
    end
    issue("the variable is not a vector of length $q"; suggestion="got $(_what(variable))")
    return nothing
end

# the initial and final times, read from the variable when free
function _times(ocp::AbstractModel, v, issue)
    needs_v = Models.has_free_initial_time(ocp) || Models.has_free_final_time(ocp)
    if needs_v && v === nothing
        return (0.0, 0.0)   # the missing variable is already reported
    end
    t0 = float(Models.initial_time(ocp, v))
    tf = float(Models.final_time(ocp, v))
    t0, tf = promote(t0, tf)
    t0 < tf || issue(
        "the initial time is not before the final time";
        suggestion="t0 = $t0, tf = $tf; check the free times in the variable",
    )
    return (t0, tf)
end

# a trajectory with values of size sz on the domain times, from what the producer gives;
# its values are real, or complex when C is true (real ones are converted)
function _trajectory(
    x::X0, vsz::Val{sz}, times, interp, what, issue, ::Val{C}
) where {X0,sz,C}
    made = try
        _make_trajectory(x, vsz, interp, first(times))
    catch e
        e isa IncorrectArgument || rethrow()
        issue("the $what is not a valid trajectory: $(e.msg)"; suggestion=_said(e))
        return nothing
    end
    made === nothing && (
        issue(
            "the $what is not a trajectory, a function or a pair (grid, values)";
            suggestion="got $(typeof(x))",
        );
        return nothing
    )
    # the size of the values given: that of the type of X when they are equal
    X, given = made
    given == sz || (
        if length(sz) < 2 && length(given) < 2 && (1,) ∉ (sz, given)
            issue(
                "the $what has dimension $(prod(given))";
                suggestion="the model gives dimension $(prod(sz))",
            )
        else
            issue(
                "the values of the $what are $(_size_text(given))";
                suggestion="the model gives $(_size_text(sz))",
            )
        end;
        return nothing
    )
    X === nothing && return nothing      # values of another rank: reported above
    t0, tf = times
    t0 < tf || return C ? to_complex(X) : X      # reported: the type only matters
    # a domain given with the trajectory must contain [t0, tf]; a sampled trajectory is
    # checked through its grid
    if !(X isa SampledTrajectory)
        inside = try
            covers(X, t0) && covers(X, tf)
        catch e
            issue("the domain of the $what cannot be read: $(Basics.static_error_text(e))")
            return nothing
        end
        inside || (
            issue(
                "the $what is defined on [$(join(domain(X), ", "))], which does not contain " *
                "[t0, tf] = [$t0, $tf]";
                suggestion="give it on a domain that contains [t0, tf]",
            );
            return nothing
        )
    end
    Y = try
        with_domain(X, times)
    catch e
        e isa Exception || rethrow()
        g = time_grid(X)
        issue(
            "the $what is not defined on [t0, tf] = [$t0, $tf]";
            suggestion=if e isa IncorrectArgument
                g === nothing ? e.msg : "its grid goes from $(first(g)) to $(last(g))"
            else
                Basics.static_error_text(e)
            end,
        )
        return nothing
    end
    # one evaluation, to check the shape of the values (a function is not known before)
    y = try
        Y(t0)
    catch e
        issue("the $what cannot be evaluated at t0 = $t0: $(Basics.static_error_text(e))")
        return nothing
    end
    ok = isempty(sz) ? y isa Number : (y isa AbstractArray{<:Number} && size(y) == sz)
    ok || (
        issue(
            "the value of the $what at t0 has the wrong shape";
            suggestion=string(
                _size_text(sz),
                isempty(sz) ? " is expected (DIM1), got " : " is expected, got ",
                _what(y),
            ),
        );
        return nothing
    )
    if C
        # the type of the result is that of `Y`, not that of `y`, for a compiled program
        Y isa Union{FunctionTrajectory,SampledTrajectory,ConstantTrajectory} &&
            return to_complex(Y)
        return _is_real(y) ? to_complex(Y) : Y
    end
    _is_real(y) || (
        issue(
            "the values of the $what are not real";
            suggestion="a real value is expected, got $(_what(y)) at t0 = $t0",
        );
        return nothing
    )
    return Y
end

# whether a value, a number or an array, is real
_is_real(y::Number) = y isa Real
_is_real(y::AbstractArray) = eltype(y) <: Real || all(z -> z isa Real, y)

# what an exception says besides its reason, for the suggestion of an issue
function _said(e::IncorrectArgument)
    said = String[]
    g, x, t = e.got, e.expected, e.suggestion
    isnothing(g) || push!(said, "got " * g)
    isnothing(x) || push!(said, "expected " * x)
    isnothing(t) || push!(said, t)
    return isempty(said) ? nothing : join(said, "; ")
end

# What is given, as a trajectory with values of size sz (nothing when they have another number
# of dimensions), and the size of the values given; nothing when it is not a trajectory.
_make_trajectory(x::AbstractTrajectory, ::Val, interp, t0) = (x, value_size(x))
function _make_trajectory(p::Tuple, vsz::Val{sz}, interp, t0) where {sz}
    length(p) == 2 || return nothing
    g, v = p
    g isa AbstractVector{<:Real} || throw(
        IncorrectArgument(
            "the grid is not a vector of real numbers";
            got=string(typeof(g)),
            context="(grid, values)",
        ),
    )
    v isa AbstractArray{<:Number} || throw(
        IncorrectArgument(
            "the values are not an array of numbers";
            got=string(typeof(v)),
            suggestion="for vector values, give a matrix with one column per time " *
                       "(for instance reduce(hcat, values)); for matrix values, stack(values)",
            context="(grid, values)",
        ),
    )
    # for arrays, the size is that of the model: a 1 × K matrix may be given for (1,)
    size = length(sz) ≥ 2 || sz == (1,) ? sz : nothing
    given, grid, vals, dom = _sampled_parts(g, v, interp, nothing, size)
    length(given) == length(sz) || return nothing, given
    return _sampled(vsz, grid, vals, interp, dom), given
end
# any other callable is a function of the time; its values are checked at t0
function _make_trajectory(f::F, ::Val{sz}, interp, t0) where {F,sz}
    (f isa Function || applicable(f, t0)) || return nothing
    return FunctionTrajectory{sz,F,Float64}(f, (-Inf, Inf)), sz
end

# what a value is, for a message
_what(y::AbstractVector) = "a $(typeof(y)) of length $(length(y))"
_what(y::AbstractArray) = "a $(typeof(y)) of size $(join(size(y), " × "))"
_what(y) = "a $(typeof(y))"
# what a value of size sz is, for a message
_size_text(::Tuple{}) = "a number"
_size_text(sz::Tuple{Int}) = "a vector of length $(sz[1])"
_size_text(sz::Tuple) = "an array of size $(join(sz, " × "))"

# ---------------------------------------------------------------------------------------
# Multipliers

# the multipliers keyed by kind, each with one value per row of the block
function _multipliers(ocp, multipliers, times, issue)
    if !(multipliers isa NamedTuple)
        issue(
            "the multipliers are not a NamedTuple keyed by constraint kind";
            suggestion="got $(typeof(multipliers)); give (path = t -> …, boundary = […], …)",
        )
        return nothing
    end
    return _each_kind(ocp, multipliers, times, issue)
end

# The kinds one after the other, each with its type, in a tuple; `nothing` stands for what an
# issue has reported: the constructor throws before it reads it.
function _each_kind(ocp, given::NamedTuple{K}, times, issue) where {K}
    return map((k, g) -> _one_kind(ocp, k, g, times, issue), map(Val, K), values(given))
end
_by_kind(::NamedTuple{K}, Ms::Tuple) where {K} = NamedTuple{K}(map(_present, Ms))
_by_kind(given, ::Nothing) = _present(nothing)

function _one_kind(ocp, kind::Val{k}, given::G, times, issue) where {k,G}
    Models.has_constraints(ocp, k) &&
        return _kind_multipliers(ocp, kind, given, times, issue)
    issue(
        "the model has no constraint of kind :$k";
        suggestion="its kinds are $(_symbols_text(Tuple(Models.constraint_kinds(ocp))))",
    )
    return nothing
end

# a tuple of symbols, as Julia displays it
function _symbols_text(ks::Tuple)
    isempty(ks) && return "()"
    return "(" * join(map(k -> ":" * String(k), ks), ", ") * (length(ks) == 1 ? ",)" : ")")
end

function _kind_multipliers(ocp, ::Val{kind}, given::G, times, issue) where {kind,G}
    what = "multipliers of :$kind"
    if given isa NamedTuple
        issue(
            "the $what are a NamedTuple";
            suggestion="give one value per row, instead of the parts lower, upper and " *
                       "equality: upper - lower for a row with two finite bounds, " *
                       "-equality for an equality, the part of the finite bound for " *
                       "another row; give 0 when they are all zero",
        )
        return nothing
    end
    b = Models.constraint_block(ocp, kind)
    r = Val(dimension(b))       # the number of rows is in the type of the block
    shape = try
        multiplier_shape(block_kind(b))
    catch e
        e isa NotImplemented || rethrow()
        issue(
            "the kind :$kind does not say the shape of its multipliers";
            suggestion="define multiplier_shape for its kind",
        )
        return nothing
    end
    M = if shape isa PathShape
        _path_multipliers(given, r, times, what, issue)
    elseif shape isa EndpointShape
        _endpoint_multipliers(given, r, what, issue)
    else
        issue(
            "the multipliers of the kind :$kind have the shape $(typeof(shape))";
            suggestion="multiplier_shape gives PathShape() or EndpointShape()",
        )
        nothing
    end
    M === nothing && return nothing
    free = isinf.(lower_bounds(b)) .& isinf.(upper_bounds(b))
    return _zero_on_free_rows(M, free, times, what, issue)
end

# the multipliers M, if they are zero on the rows without a finite bound (a function of its own:
# `juliac --trim=safe` refuses the text of the issue where `what` is built)
function _zero_on_free_rows(M, free, times, what, issue)
    _zero_where(M, free, times) && return M
    issue(
        "the $what are not zero where they must be";
        suggestion="the multiplier of a row without a finite bound is zero",
    )
    return nothing
end

# for a kind of path shape: a trajectory, or 0
function _path_multipliers(x::Real, r::Val, times, what, issue)
    iszero(x) && return _zero_trajectory(r, times)
    issue(
        "the $what is not a trajectory, a function or a pair (grid, values)";
        suggestion="got $(_what(x)); only 0 stands for a trajectory",
    )
    return nothing
end
function _path_multipliers(x::X0, ::Val{R}, times, what, issue) where {X0,R}
    return _trajectory(
        x, Val(vector_size(R)), times, PiecewiseConstant(), what, issue, Val(false)
    )
end

function _zero_trajectory(::Val{R}, (t0, tf)) where {R}
    z = R == 1 ? 0.0 : zeros(R)
    # when t0 < tf does not hold, the times are already reported
    dom = t0 < tf ? (t0, tf) : (oftype(t0, -Inf), oftype(tf, Inf))
    return ConstantTrajectory{vector_size(R),typeof(z),typeof(t0)}(z, dom)
end

# for a kind of endpoint shape: a number (one row), a vector, or 0
function _endpoint_multipliers(x, ::Val{R}, what, issue) where {R}
    R == 1 && x isa Real && return float(x)
    R ≥ 2 && x isa Real && iszero(x) && return zeros(typeof(float(x)), R)
    if R ≥ 2 && x isa AbstractVector{<:Real} && length(x) == R
        return float.(collect(x))
    end
    issue(
        "the $what have the wrong shape";
        suggestion=if R == 1
            "a real number is expected (one row), got $(_what(x))"
        else
            "a real vector of length $R is expected, or 0, got $(_what(x))"
        end,
    )
    return nothing
end

# whether the values are zero on the rows of the mask: on every node of a sampled
# trajectory, at t0 for another trajectory
_zero_where(x::Real, mask, times) = !mask[1] || iszero(x)
_zero_where(x::AbstractVector, mask, times) = all(iszero, x[mask])
function _zero_where(X::SampledTrajectory, mask, times)
    v = values(X)
    v isa AbstractVector && return !mask[1] || all(iszero, v)
    return all(iszero, v[mask, :])
end
function _zero_where(X::AbstractTrajectory, mask, times)
    t0, tf = times
    t0 < tf || return true
    return all(t -> _zero_where(X(t), mask, times), (t0, (t0 + tf) / 2, tf))
end

# ---------------------------------------------------------------------------------------
# Getters

"""
$(TYPEDSIGNATURES)

The model of a solution.
"""
model(sol::AbstractSolution) = sol.model

Models.state(sol::AbstractSolution) = sol.state
Models.control(sol::AbstractSolution) = sol.control
Models.variable(sol::AbstractSolution) = sol.variable

"""
$(TYPEDSIGNATURES)

The costate of a solution, a trajectory whose values have the shape of the state, and are
complex when the state is (`nothing` when not given).
"""
costate(sol::AbstractSolution) = sol.costate

"""
$(TYPEDSIGNATURES)

``p^0``: `-1` for `:min` and `+1` for `:max` in the normal case, `0` in the abnormal one.
"""
costate_normalisation(sol::AbstractSolution) = sol.costate_normalisation

Models.initial_time(sol::AbstractSolution) = sol.times[1]
Models.final_time(sol::AbstractSolution) = sol.times[2]
Trajectories.time_grid(sol::AbstractSolution) = time_grid(Models.state(sol))

Models.objective(sol::AbstractSolution) = sol.objective

"The number of iterations, as reported (`nothing` when not given)."
iterations(sol::AbstractSolution) = sol.iterations
"The status, as reported."
status(sol::AbstractSolution) = sol.status
"The message, as reported."
message(sol::AbstractSolution) = sol.message
"Whether the producer succeeded, as reported."
successful(sol::AbstractSolution) = sol.successful
"Anything else the producer keeps, as stored, not to be changed."
infos(sol::AbstractSolution) = sol.infos
"""
$(TYPEDSIGNATURES)

Whether the multipliers of the constraints of kind `kind` were given.
"""
has_multipliers(sol::AbstractSolution, kind::Symbol) = haskey(sol.multipliers, kind)

# Labels and kinds may be given as strings, as in the getters of a model: they are converted
# here, and nothing of a solution holds a string.
function has_multipliers(sol::AbstractSolution, kind::AbstractString)
    return has_multipliers(sol, Constraints._label(kind, "kind"))
end
function multipliers(sol::AbstractSolution, kind::AbstractString)
    return multipliers(sol, Constraints._label(kind, "kind"))
end
function multiplier(sol::AbstractSolution, label::AbstractString)
    return multiplier(sol, Constraints._label(label))
end
function computed_violation(sol::AbstractSolution, label::AbstractString; grid=nothing)
    return computed_violation(sol, Constraints._label(label); grid)
end

"""
$(TYPEDSIGNATURES)

The multipliers of the block of `kind`, one value per row: a function of the time for a kind
of path shape, a vector (a number for one row) for a kind of endpoint shape, as stored, not
to be changed. The bounds of the row, given by `lower_bounds` and `upper_bounds` of the
block, say how to read it:

- one finite bound: non-negative, for the lower bound as for the upper one;
- two finite bounds, equalities included: signed, positive when the upper bound is active,
  negative when the lower one is;
- no finite bound: zero.

A `PreconditionError` when they were not given.
"""
function multipliers(sol::AbstractSolution, kind::Symbol)
    has_multipliers(sol, kind) || _check_kind(sol, kind)
    has_multipliers(sol, kind) || throw(
        PreconditionError(
            "the multipliers of :$kind were not given";
            suggestion="check has_multipliers(sol, :$kind) first",
            context="multipliers",
        ),
    )
    return sol.multipliers[kind]
end

# Throws for a symbol that is not a kind, and for a label, which is that of `multiplier`. The
# kinds are those of the package and of the model: the methods of `constraint_kind`, with those
# of the extensions, cannot be asked in a compiled program.
function _check_kind(sol, kind)
    ocp = model(sol)
    kind in Constraints.KINDS && return nothing
    any(b -> kind_symbol(block_kind(b)) === kind, values(ocp.constraints)) && return nothing
    if kind in Models.constraint_labels(ocp)
        k = first(Models.constraint_rows(ocp, kind))
        throw(
            IncorrectArgument(
                ":$kind is the label of a constraint, not a kind";
                got=":$kind",
                expected="a kind, as :$k",
                suggestion="write multiplier(sol, :$kind), or multipliers(sol, :$k)",
                context="multipliers",
            ),
        )
    end
    return throw(
        IncorrectArgument(
            "the model has no constraint of kind :$kind";
            suggestion=Constraints.KINDS_TEXT,
            context="multipliers",
        ),
    )
end

"""
$(TYPEDSIGNATURES)

The multipliers of the rows of the constraint `label`, in the order of its declaration, as
`multipliers` gives them for its block.

Box constraints on the same component are merged by `build` into one row, whose bounds
`constraint_bounds(ocp, label)` gives and whose multiplier is shared by their labels. With
`u(t) ≥ 0` and `u(t) ≤ 1` under two labels, the row is `0 ≤ u(t) ≤ 1`: both labels give
the same signed multiplier, negative when ``u = 0`` is active. Constraints of another kind
are not merged: each row has its own multiplier.
"""
function multiplier(sol::AbstractSolution, label::Symbol)
    ocp = model(sol)
    kind = kind_symbol(declaration_kind(Models.constraint(ocp, label)))
    r = rows(Models.constraint_block(ocp, kind), label)
    return _select(multipliers(sol, kind), r)
end

_select(x::Real, r) = x
_select(x::AbstractVector, r) = length(r) == 1 ? x[r[1]] : x[r]
_select(X::AbstractTrajectory{()}, r) = X
function _select(X::AbstractTrajectory, r)
    return r == 1:dimension(X) ? X : SelectedTrajectory(X, r)
end

# ---------------------------------------------------------------------------------------
# Computed violation
# ---------------------------------------------------------------------------------------

"""
    arguments_along(shape, t, x, u, v)

The arguments of a callback of shape `shape` called at each time of a solution, from the
time, the state, the control and the variable: `(t, x, u, v)` for `PathShape()`.
`nothing`, the default, for a shape that is not called at each time, or not known.

**Domain interface** (hook): with `arguments_at_ends`, it makes the constraints of a new
shape known to `computed_violation` and to `TestKit.check_solution`.
"""
arguments_along(::AbstractShape, t, x, u, v) = nothing
arguments_along(::PathShape, t, x, u, v) = (t, x, u, v)

"""
    arguments_at_ends(shape, d, x0, xf, v, at)

The arguments of a callback of shape `shape` called once for a solution, from the states at
the initial and final times and the variable: `(x0, xf, v)` for `EndpointShape()`. `d` is
the declaration of the constraint (`nothing` for a cost), and `at(name)` the state at the
time point `name`. `nothing`, the default, for a shape that is not called once, or not
known.

**Domain interface** (hook): see `arguments_along`.
"""
arguments_at_ends(::AbstractShape, d, x0, xf, v, at) = nothing
arguments_at_ends(::EndpointShape, d, x0, xf, v, at) = (x0, xf, v)

"""
$(TYPEDSIGNATURES)

The violation of the constraints as reported by the producer (`nothing` when not given).
`computed_violation` computes it.
"""
constraints_violation(sol::AbstractSolution) = sol.constraints_violation

"""
    computed_violation(sol; grid)
    computed_violation(sol, label; grid)

The violation of the constraints, computed from the trajectories: the largest over the
constraints of the model whose violation can be computed (below; the others are left out),
or that of the constraint `label`. A constraint on all times is evaluated on `grid`, by
default the grid of the state; a `PreconditionError` when there is none. The violation of a
row with bounds ``c_l`` and ``c_u`` at a value ``c`` is ``\\max(c_l - c, c - c_u, 0)``. It
can be computed for the kinds of the package, those of the quantum models included; for a
kind of an extension, whose callbacks have a shape of their own, a `PreconditionError` is
thrown when its label is given. It is `Inf` for a constraint at a time point outside
``[t_0, t_f]``, as a fixed one after a free final time. `constraints_violation(sol)` is the
violation reported by the producer. A point of `grid` outside ``[t_0, t_f]``, by more than the
rounding that the trajectories accept, is an error.
"""
function computed_violation(sol::AbstractSolution; grid=nothing)
    check_grid(sol, grid, "computed_violation")
    viol = _violation_of_blocks(sol, grid === nothing ? time_grid(sol) : grid)
    viol === nothing || return viol
    return mapreduce(max, Models.constraint_labels(model(sol)); init=0.0) do l
        return something(_computed_violation(sol, l, grid), 0.0)
    end
end

function computed_violation(sol::AbstractSolution, label::Symbol; grid=nothing)
    check_grid(sol, grid, "computed_violation")
    viol = _computed_violation(sol, label, grid)
    viol === nothing || return viol
    kind = declaration_kind(Models.constraint(model(sol), label))
    return throw(
        PreconditionError(
            "the violation of :$label is not computed: the callbacks of its kind " *
            ":$(kind_symbol(kind)) have an unknown shape";
            suggestion="compute it with constraint_function(ocp, :$label)",
            context="computed_violation",
        ),
    )
end

# throws when points of the grid given are not in the domain of the state, which is [t0, tf] up
# to the tolerance of the trajectories
check_grid(sol, ::Nothing, context) = nothing
function check_grid(sol, grid, context)
    out = [t for t in grid if !covers(Models.state(sol), t)]
    isempty(out) && return nothing
    t0, tf = Models.initial_time(sol), Models.final_time(sol)
    n = length(out)
    return throw(
        IncorrectArgument(
            "$n point$(n == 1 ? "" : "s") of the grid $(n == 1 ? "is" : "are") outside " *
            "[t0, tf] = [$t0, $tf]";
            got=join(first(out, 5), ", ") * (n > 5 ? ", …" : ""),
            suggestion="give times in [t0, tf], for example range($t0, $tf; length=101)",
            context,
        ),
    )
end

# The violation of all the constraints, block by block. `nothing` when it has to be computed
# label by label: no grid, or a constraint that is not read here.
function _violation_of_blocks(sol, grid)
    grid === nothing && return nothing
    _is_read_here(model(sol)) || return nothing
    return max(
        0.0, map(b -> _block_violation(sol, b, grid), values(model(sol).constraints))...
    )
end

# Whether the violation is computed from the blocks, whose types are in that of the model: it
# then compiles with `juliac --trim=safe`, for a label known at run time too. Otherwise it is
# computed from the declarations, whose types are not known to the compiler. A solution has no
# values of the extension arguments.
function _is_read_here(ocp)
    return isempty(Models.extension_arguments(ocp)) &&
           all(_is_read_here, values(ocp.constraints))
end
_is_read_here(b::AbstractConstraintBlock) = label_parts(b) !== nothing
_is_read_here(b::BoxBlock) = b.kind isa Union{StateBox,ControlBox,VariableBox}
function _is_read_here(b::NonlinearBlock)
    shape = argument_shape(b.kind)
    return shape !== nothing && has_plain_arguments(shape)
end
# The same for one label: a nonlinear kind of an extension can make its block, or the function
# of a declaration (`constraint_function`), in its own way.
function _is_read_by_label(ocp)
    return _is_read_here(ocp) && all(_has_pieces, values(ocp.constraints))
end
_has_pieces(b::AbstractConstraintBlock) = true
_has_pieces(b::NonlinearBlock) = b.f! isa Stacked && has_plain_bounds(b.kind)

"""
    has_plain_arguments(shape)

Whether the arguments that `arguments_along` or `arguments_at_ends` gives for `shape` do not
depend on the declaration of the constraint (as a time point of its own): the constraints of a
kind are then evaluated together. The default is `false`: they are evaluated one by one.

**Domain interface** (hook): see `arguments_along`.
"""
has_plain_arguments(::AbstractShape) = false
has_plain_arguments(::Union{PathShape,EndpointShape}) = true

"""
    label_parts(block)

For a block whose constraints have each its own function, `(functions, data)`: the in-place
functions, a `NamedTuple` by label, each of which writes the rows of its label, and `data(label)`,
given to `arguments_at_ends` in place of the declaration, with the fields that it reads. The
violation of these constraints is then computed without their declarations. The default is
`nothing`: it is computed from the declarations, with the same result.

**Domain interface** (hook): see `arguments_along`.
"""
label_parts(::AbstractConstraintBlock) = nothing

# The values of some rows of a block, a vector: components of the argument number P, or what a
# function in place writes. Types and not closures: the arguments are then specialised.
struct _BoxValues{P} <: Function
    indices::Vector{Int}
end
function (f::_BoxValues{P})(args::Vararg{Any,N}) where {P,N}
    a = args[P]
    return a isa Number ? fill(a, length(f.indices)) : a[f.indices]     # dimension 1
end
struct _WrittenValues{C,F} <: Function
    f!::F
    n::Int
end
function (f::_WrittenValues{C})(args::Vararg{Any,N}) where {C,N}
    return Models._written(f.f!, Val(C), f.n, args...)
end

# the violation of the rows of a block: all of them, or the rows `r` of `label`
function _block_violation(sol, b::AbstractConstraintBlock, grid)
    return _rows_violation(sol, b, nothing, eachindex(lower_bounds(b)), grid)
end

function _rows_violation(sol, b::BoxBlock, label, r, grid)
    # among the arguments of the shape: `(t, x, u, v)`, or `(x0, xf, v)` for the variable
    f = _BoxValues{b.kind isa StateBox ? 2 : 3}(b.indices[r])
    return _function_violation(f, sol, b, nothing, label, r, grid)
end
function _rows_violation(sol, b::NonlinearBlock, ::Nothing, r, grid)
    return _written_violation(sol, b, b.f!, nothing, nothing, r, grid)
end
# the function of the label only: the piece on its rows
function _rows_violation(sol, b::NonlinearBlock, label::Symbol, r, grid)
    return _largest(b.f!.ranges, b.f!.fs) do rows, f!
        first(rows) == first(r) || return 0.0
        return _written_violation(sol, b, f!, nothing, label, r, grid)
    end
end
function _rows_violation(sol, b::AbstractConstraintBlock, label, _, grid)
    functions, data = label_parts(b)
    return _largest(keys(functions), values(functions)) do l, f!
        label === nothing || label === l || return 0.0
        return _written_violation(sol, b, f!, data(l), l, rows(b, l), grid)
    end
end

function _written_violation(sol, b, f!::F, d, label, r, grid) where {F}
    f = _WrittenValues{is_complex(model(sol).state),F}(f!, length(r))
    return _function_violation(f, sol, b, d, label, r, grid)
end
function _function_violation(f::F, sol, b, d, label, r, grid) where {F}
    lb, ub = lower_bounds(b)[r], upper_bounds(b)[r]
    return _violation_of(f, sol, argument_shape(block_kind(b)), d, label, lb, ub, grid)
end

# the largest `f(a[i], b[i])`, and 0: unrolled, so that every call has a known type
@generated function _largest(f::F, a::Tuple, b::Tuple) where {F}
    steps = [:(m = max(m, f(a[$i], b[$i]))) for i in 1:fieldcount(a)]
    return :(m = 0.0; $(steps...); m)
end

# The violation of a constraint, or of several, whose values are `f(args...)`, with the
# arguments of its shape: at the ends, or on the grid.
function _violation_of(f::F, sol::AbstractSolution, shape, d, label, lb, ub, grid) where {F}
    x, u, v = Models.state(sol), Models.control(sol), Models.variable(sol)
    t0, tf = Models.initial_time(sol), Models.final_time(sol)
    outside = Ref(false)
    ends = arguments_at_ends(shape, d, x(t0), x(tf), v, _state_at(sol, outside))
    outside[] && return Inf
    ends === nothing || return _violation(f(ends...), lb, ub)
    g = grid === nothing ? time_grid(sol) : grid
    g === nothing && _throw_no_grid(label)
    return mapreduce(max, g; init=0.0) do t
        args = arguments_along(shape, t, x(t), u === nothing ? nothing : u(t), v)
        return _violation(f(args...), lb, ub)
    end
end
@noinline function _throw_no_grid(label)
    return throw(
        PreconditionError(
            "the state has no grid, and no grid is given";
            suggestion="give one: computed_violation(sol, :$label; grid = …)",
            context="computed_violation",
        ),
    )
end

# The state at the time point of a given name. A fixed time point can be after a free final
# time: `outside` is then set, and the value is that at the final time.
function _state_at(sol, outside)
    x, v = Models.state(sol), Models.variable(sol)
    return function (nm)
        return Times.on_point(Models.times(model(sol)), Symbol(nm)) do p
            τ = time_value(p, v)
            covers(x, τ) && return x(τ)
            outside[] = true
            return x(Models.final_time(sol))
        end
    end
end

# the violation of one constraint, nothing when the shape of its callback is not known
function _computed_violation(sol, label, grid)
    ocp = model(sol)
    _is_read_by_label(ocp) || return _declared_violation(sol, label, grid)
    return Models._with_block(ocp, label, "constraint") do b, r
        return _rows_violation(sol, b, label, r, grid)
    end
end

# the same from the declaration
function _declared_violation(sol, label, grid)
    ocp = model(sol)
    d = Models.constraint(ocp, label)
    shape = argument_shape(declaration_kind(d))
    shape === nothing && return nothing
    x, u, v = Models.state(sol), Models.control(sol), Models.variable(sol)
    t0, tf = Models.initial_time(sol), Models.final_time(sol)
    # the arguments first: nothing else is asked of a kind of unknown shape
    ends = arguments_at_ends(shape, d, x(t0), x(tf), v, _state_at(sol, Ref(false)))
    if ends === nothing
        at_t0 = arguments_along(shape, t0, x(t0), u === nothing ? nothing : u(t0), v)
        at_t0 === nothing && return nothing
    end
    isempty(Models.extension_arguments(ocp)) || throw(
        PreconditionError(
            "the model has extension arguments, of which a solution has no values";
            suggestion="compute the violation with constraint_function(ocp, :$label)",
            context="computed_violation",
        ),
    )
    lb, ub = Models.constraint_bounds(ocp, label)
    f = Models.constraint_function(ocp, label)
    return _violation_of(f, sol, shape, d, label, lb, ub, grid)
end

# the time of the time point of name nm, nothing when it is outside [t0, tf]: a fixed time
# point can be after a free final time
function point_time(sol, nm)
    p = find_point(Models.times(model(sol)), Symbol(nm))
    τ = time_value(p, Models.variable(sol))
    return covers(Models.state(sol), τ) ? τ : nothing
end

# the shape of the arguments of constraint_function for a kind
# (nothing when the kind does not say it)
function argument_shape(kind)
    try
        kind isa AbstractBoxKind && return multiplier_shape(kind)
        # `applicable` is not for a compiled program
        kind isa AbstractNonlinearKind && return signature(kind)
        applicable(signature, kind) && return signature(kind)
    catch e
        e isa NotImplemented || rethrow()
    end
    return nothing
end

function _violation(c, lb, ub)
    return maximum(eachindex(lb); init=0.0) do i
        return max(lb[i] - c[i], c[i] - ub[i], zero(float(c[i])))
    end
end

for f in (
    :state_dimension,
    :state_name,
    :state_components,
    :control_dimension,
    :control_name,
    :control_components,
    :variable_dimension,
    :variable_name,
    :variable_components,
    :time_name,
    :initial_time_name,
    :final_time_name,
    :has_fixed_initial_time,
    :has_free_initial_time,
    :has_fixed_final_time,
    :has_free_final_time,
)
    @eval Models.$f(sol::AbstractSolution) = Models.$f(model(sol))
end
Objective.criterion(sol::AbstractSolution) = criterion(model(sol))

function Base.show(io::IO, sol::AbstractSolution)
    print(io, nameof(typeof(sol)), "(status = :", status(sol))
    print(io, ", objective = ", Models.objective(sol), ")")
    return nothing
end

end
