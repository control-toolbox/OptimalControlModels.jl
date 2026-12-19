"""
Test problems, with the values their getters must return, for any package that consumes
models. Each problem is a function returning a `TestProblem`: a fresh pre-model and the
expected getter values.
"""
module TestKit

using DocStringExtensions: TYPEDEF, TYPEDFIELDS, TYPEDSIGNATURES
using Logging: with_logger, NullLogger
using ..Basics
using ..PreModels
using ..Constraints:
    constraint!,
    block_function,
    AbstractShape,
    PathShape,
    EndpointShape,
    AbstractConstraintBlock,
    AbstractBoxKind,
    box_argument,
    NonlinearBlock,
    BoxBlock,
    block_kind,
    kind_symbol,
    signature
using ..Objective: AbstractObjectiveTerm, MayerTerm, LagrangeTerm, terms
using ..Models
using ..Constraints: rows, declaration_kind
using ..Arguments: is_complex
using ..Trajectories: AbstractTrajectory, time_grid
using ..Times: interior_points, time_value, is_free, time_index
using ..Solutions
using ..Solutions:
    argument_shape, arguments_along, arguments_at_ends, check_grid, point_time

export TestProblem, problems, problem
export check_getters, check_round_trip, check_conventions, check_problem
export sample_arguments, term_callback, block_callbacks
export exact_solutions, exact_solution, check_solution

"""
$(TYPEDEF)

A test problem: its name, a fresh pre-model, and the expected values of getters, as a
`NamedTuple` keyed by getter name (for instance `state_dimension = 2`).

$(TYPEDFIELDS)
"""
struct TestProblem
    "name of the problem"
    name::Symbol
    "a fresh pre-model, ready to build"
    pre::PreModel
    "expected getter values, keyed by getter name"
    expected::NamedTuple
end

# ---------------------------------------------------------------------------------------
# Problems
# ---------------------------------------------------------------------------------------

function double_integrator_energy()
    pre = PreModel()
    time!(pre; t0=0, tf=1)
    state!(pre, 2, "x", ["q", "v"])
    control!(pre, 1)
    dynamics!(pre, (dx, t, x, u, v) -> (dx[1]=x[2]; dx[2]=u; nothing))
    objective!(pre, :min; lagrange=(t, x, u, v) -> u^2 / 2)
    constraint!(
        pre,
        :boundary;
        f=(r, x0, xf, v) -> (r[1]=x0[1]; r[2]=x0[2]; r[3]=xf[1]; r[4]=xf[2]; nothing),
        lb=[-1, 0, 0, 0],
        ub=[-1, 0, 0, 0],
        label=:endpoints,
    )
    time_dependence!(pre; autonomous=true)
    return TestProblem(
        :double_integrator_energy,
        pre,
        (
            state_dimension=2,
            control_dimension=1,
            variable_dimension=0,
            state_name="x",
            state_components=["q", "v"],
            control_components=["u"],
            time_name="t",
            initial_time=0.0,
            final_time=1.0,
            has_free_initial_time=false,
            has_free_final_time=false,
            criterion=:min,
            has_mayer_cost=false,
            has_lagrange_cost=true,
            is_autonomous=true,
            has_control=true,
            has_variable=false,
            constraint_kinds=(:boundary,),
            dim_boundary_constraints_nl=4,
            dim_path_constraints_nl=0,
            dim_state_constraints_box=0,
            dim_control_constraints_box=0,
            dim_variable_constraints_box=0,
            constraint_labels=[:endpoints],
        ),
    )
end

function double_integrator_time()
    pre = PreModel()
    variable!(pre, 1, "tf")
    time!(pre; t0=0, indf=1)
    state!(pre, 2)
    control!(pre, 1)
    dynamics!(pre, (dx, t, x, u, v) -> (dx[1]=x[2]; dx[2]=u; nothing))
    objective!(pre, :min; mayer=(x0, xf, v) -> v)
    constraint!(
        pre,
        :boundary;
        f=(r, x0, xf, v) -> (r[1:2].=x0; r[3:4].=xf; nothing),
        lb=[-1, 0, 0, 0],
        ub=[-1, 0, 0, 0],
    )
    constraint!(pre, :control; lb=-1, ub=1)
    constraint!(pre, :variable; lb=0.05)
    time_dependence!(pre; autonomous=true)
    return TestProblem(
        :double_integrator_time,
        pre,
        (
            state_dimension=2,
            control_dimension=1,
            variable_dimension=1,
            state_components=["x₁", "x₂"],
            variable_components=["tf"],
            initial_time=0.0,
            has_free_initial_time=false,
            has_free_final_time=true,
            final_time_index=1,
            criterion=:min,
            has_mayer_cost=true,
            has_lagrange_cost=false,
            is_autonomous=true,
            has_control=true,
            has_variable=true,
            constraint_kinds=(:boundary, :control, :variable),
            dim_boundary_constraints_nl=4,
            dim_control_constraints_box=1,
            dim_variable_constraints_box=1,
            dim_state_constraints_box=0,
            constraint_labels=[:boundary_1, :control_1, :variable_1],
        ),
    )
end

function goddard()
    Cd, β, Tmax, b = 310.0, 500.0, 3.5, 2.0
    r0, v0, m0, mf, vmax = 1.0, 0.0, 1.0, 0.6, 0.1
    function f!(dx, t, x, u, v)
        r, w, m = x[1], x[2], x[3]
        D = Cd * w^2 * exp(-β * (r - 1))
        dx[1] = w
        dx[2] = -D / m - 1 / r^2 + Tmax * u / m
        dx[3] = -b * Tmax * u
        return nothing
    end
    pre = PreModel()
    variable!(pre, 1, "tf")
    time!(pre; t0=0, indf=1)
    state!(pre, 3, "x", ["r", "v", "m"])
    control!(pre, 1)
    dynamics!(pre, f!)
    objective!(pre, :max; mayer=(x0, xf, v) -> xf[1])
    constraint!(
        pre,
        :boundary;
        f=(c, x0, xf, v) -> (c[1:3].=x0; c[4]=xf[3]; nothing),
        lb=[r0, v0, m0, mf],
        ub=[r0, v0, m0, mf],
        label=:endpoints,
    )
    constraint!(pre, :state; rg=1, lb=r0, label=:r_min)
    constraint!(pre, :state; rg=2, lb=0, ub=vmax, label=:v_box)
    constraint!(pre, :state; rg=3, lb=mf, ub=m0, label=:m_box)
    constraint!(pre, :control; lb=0, ub=1, label=:u_box)
    constraint!(pre, :variable; lb=0.01, label=:tf_min)
    time_dependence!(pre; autonomous=true)
    return TestProblem(
        :goddard,
        pre,
        (
            state_dimension=3,
            control_dimension=1,
            variable_dimension=1,
            state_components=["r", "v", "m"],
            criterion=:max,
            has_mayer_cost=true,
            has_lagrange_cost=false,
            has_free_final_time=true,
            final_time_index=1,
            constraint_kinds=(:boundary, :state, :control, :variable),
            dim_boundary_constraints_nl=4,
            dim_state_constraints_box=3,
            dim_control_constraints_box=1,
            dim_variable_constraints_box=1,
            constraint_labels=[:endpoints, :r_min, :v_box, :m_box, :u_box, :tf_min],
        ),
    )
end

function free_times()
    pre = PreModel()
    variable!(pre, 2, "w", ["t0", "tf"])
    time!(pre; ind0=1, indf=2, time_name=:s)
    state!(pre, 1, "y")
    control!(pre, 1, "c")
    dynamics!(pre, (dx, t, x, u, v) -> (dx[1]=u; nothing))
    objective!(pre, :min; mayer=(x0, xf, v) -> v[2] - v[1], lagrange=(t, x, u, v) -> x^2)
    constraint!(
        pre,
        :boundary;
        f=(r, x0, xf, v) -> (r[1]=x0; r[2]=xf; nothing),
        lb=[0, 1],
        ub=[0, 1],
    )
    constraint!(pre, :variable; rg=2, lb=0.1, ub=10)
    time_dependence!(pre; autonomous=true)
    return TestProblem(
        :free_times,
        pre,
        (
            state_dimension=1,
            state_components=["y"],
            control_components=["c"],
            variable_dimension=2,
            variable_components=["t0", "tf"],
            time_name="s",
            has_free_initial_time=true,
            has_free_final_time=true,
            initial_time_index=1,
            final_time_index=2,
            has_mayer_cost=true,
            has_lagrange_cost=true,
            constraint_kinds=(:boundary, :variable),
        ),
    )
end

function control_free()
    pre = PreModel()
    variable!(pre, 1, "a")
    time!(pre; t0=0, tf=1)
    state!(pre, 1)
    dynamics!(pre, (dx, t, x, u, v) -> (dx[1]=v * x; nothing))
    objective!(pre, :min; mayer=(x0, xf, v) -> (xf - 2)^2)
    constraint!(pre, :boundary; f=(r, x0, xf, v) -> (r[1]=x0; nothing), lb=1, ub=1)
    constraint!(pre, :variable; lb=-5, ub=5)
    time_dependence!(pre; autonomous=true)
    return TestProblem(
        :control_free,
        pre,
        (
            state_dimension=1,
            control_dimension=0,
            control_name="",
            control_components=String[],
            variable_dimension=1,
            has_control=false,
            is_control_free=true,
            has_variable=true,
            dim_control_constraints_box=0,
        ),
    )
end

function variable_only()
    pre = PreModel()
    variable!(pre, 2, "p")
    time!(pre; t0=0, tf=2)
    state!(pre, 2)
    dynamics!(pre, (dx, t, x, u, v) -> (dx[1]=v[1] * x[2]; dx[2]=-v[2] * x[1]; nothing))
    objective!(pre, :min; mayer=(x0, xf, v) -> sum(abs2, xf) + sum(abs2, v))
    constraint!(pre, :boundary; f=(r, x0, xf, v) -> (r.=x0; nothing), lb=[1, 0], ub=[1, 0])
    time_dependence!(pre; autonomous=true)
    return TestProblem(
        :variable_only,
        pre,
        (
            state_dimension=2,
            control_dimension=0,
            variable_dimension=2,
            variable_components=["p₁", "p₂"],
            has_control=false,
            has_variable=true,
            constraint_kinds=(:boundary,),
        ),
    )
end

function partial_dynamics()
    pre = PreModel()
    time!(pre; t0=0, tf=1)
    state!(pre, 3)
    control!(pre, 2)
    dynamics!(pre, 3, (dx, t, x, u, v) -> (dx[1]=u[2]; nothing))
    dynamics!(pre, 1:2, (dx, t, x, u, v) -> (dx[1]=x[2]; dx[2]=u[1]; nothing))
    objective!(pre, :min; lagrange=(t, x, u, v) -> sum(abs2, u))
    constraint!(
        pre,
        :boundary;
        f=(r, x0, xf, v) -> (r[1:3].=x0; r[4:6].=xf; nothing),
        lb=[0, 0, 0, 1, 0, 1],
        ub=[0, 0, 0, 1, 0, 1],
    )
    time_dependence!(pre; autonomous=true)
    return TestProblem(
        :partial_dynamics, pre, (state_dimension=3, control_dimension=2, n_dynamics_parts=2)
    )
end

function all_constraints()
    pre = PreModel()
    variable!(pre, 2)
    time!(pre; t0=0, tf=1)
    state!(pre, 2)
    control!(pre, 2)
    dynamics!(pre, (dx, t, x, u, v) -> (dx.=u .+ v; nothing))
    objective!(
        pre, :max; mayer=(x0, xf, v) -> xf[1], lagrange=(t, x, u, v) -> -sum(abs2, u)
    )
    constraint!(pre, :state; lb=[-10, -10], ub=[10, 10], label=:x_box)
    constraint!(pre, :state; rg=2, lb=-1, ub=20, label=:x2_box)   # merged with :x_box
    constraint!(pre, :control; rg=2, lb=0, label=:u2_pos)
    constraint!(pre, :variable; rg=1:2, lb=[0, 0], ub=[1, 1], label=:v_box)
    constraint!(
        pre, :path; f=(r, t, x, u, v) -> (r[1]=x[1] + u[1]; nothing), ub=1, label=:mixed
    )
    constraint!(
        pre,
        :path;
        f=(r, t, x, u, v) -> (r[1]=u[1]; r[2]=u[2]; nothing),
        lb=[-1, -1],
        ub=[1, 1],
        label=:u_nl,
    )
    constraint!(
        pre,
        :boundary;
        f=(r, x0, xf, v) -> (r.=x0; nothing),
        lb=[0, 0],
        ub=[0, 0],
        label=:x0,
    )
    time_dependence!(pre; autonomous=false)
    return TestProblem(
        :all_constraints,
        pre,
        (
            criterion=:max,
            has_mayer_cost=true,
            has_lagrange_cost=true,
            is_autonomous=false,
            constraint_kinds=(:state, :control, :variable, :path, :boundary),
            dim_state_constraints_box=2,
            dim_control_constraints_box=1,
            dim_variable_constraints_box=2,
            dim_path_constraints_nl=3,
            dim_boundary_constraints_nl=2,
            constraint_labels=[:x_box, :x2_box, :u2_pos, :v_box, :mixed, :u_nl, :x0],
        ),
    )
end

function nonautonomous()
    pre = PreModel()
    time!(pre; t0=1, tf=3)
    state!(pre, 1)
    control!(pre, 1)
    dynamics!(pre, (dx, t, x, u, v) -> (dx[1]=t * u; nothing))
    objective!(pre, :min; lagrange=(t, x, u, v) -> t * u^2)
    constraint!(pre, :path; f=(r, t, x, u, v) -> (r[1]=x - t; nothing), lb=-1, ub=1)
    time_dependence!(pre; autonomous=false)
    return TestProblem(
        :nonautonomous,
        pre,
        (
            initial_time=1.0,
            final_time=3.0,
            is_autonomous=false,
            is_nonautonomous=true,
            dim_path_constraints_nl=1,
        ),
    )
end

function linear_max()
    pre = PreModel()
    time!(pre; t0=0, tf=1)
    state!(pre, 1)
    control!(pre, 1)
    dynamics!(pre, (dx, t, x, u, v) -> (dx[1]=u; nothing))
    objective!(pre, :max; mayer=(x0, xf, v) -> xf)
    constraint!(
        pre, :boundary; f=(r, x0, xf, v) -> (r[1]=x0; nothing), lb=0, ub=0, label=:start
    )
    constraint!(pre, :control; lb=-1, ub=1, label=:u_box)
    time_dependence!(pre; autonomous=true)
    return TestProblem(
        :linear_max,
        pre,
        (
            state_dimension=1,
            control_dimension=1,
            variable_dimension=0,
            criterion=:max,
            has_mayer_cost=true,
            has_lagrange_cost=false,
            constraint_kinds=(:boundary, :control),
            constraint_labels=[:start, :u_box],
        ),
    )
end

const _PROBLEMS = (
    double_integrator_energy=double_integrator_energy,
    double_integrator_time=double_integrator_time,
    linear_max=linear_max,
    goddard=goddard,
    free_times=free_times,
    control_free=control_free,
    variable_only=variable_only,
    partial_dynamics=partial_dynamics,
    all_constraints=all_constraints,
    nonautonomous=nonautonomous,
)

"""
$(TYPEDSIGNATURES)

The names of the test problems.
"""
problems() = collect(keys(_PROBLEMS))

"""
$(TYPEDSIGNATURES)

A fresh instance of the test problem `name`.
"""
function problem(name::Symbol)
    haskey(_PROBLEMS, name) || throw(
        IncorrectArgument(
            "unknown test problem :$name";
            suggestion="see TestKit.problems()",
            context="TestKit.problem",
        ),
    )
    return _PROBLEMS[name]()
end

# ---------------------------------------------------------------------------------------
# Checkers
# ---------------------------------------------------------------------------------------

# the getters: exported by the package (same on every version)
_is_api(M::Module, s::Symbol) = isdefined(M, s) && Base.isexported(M, s)

const _NOT_GETTERS = (
    :build, :validate, :rebuild, :add_constraint, :remove_constraint, :update_constraint
)

"The modules that export the getters of a model."
getter_modules(::AbstractModel) = (parentmodule(@__MODULE__),)

function _getter(ocp::AbstractModel, s::Symbol)
    s === :n_dynamics_parts && return ocp -> length(dynamics_parts(ocp))
    for M in getter_modules(ocp)
        _is_api(M, s) && !(s in _NOT_GETTERS) || continue
        f = getfield(M, s)
        f isa Function && return f
    end
    return throw(
        IncorrectArgument(
            "$s is not a getter of this model";
            suggestion="give a getter of the public API that applies to this model",
            context="check_getters",
        ),
    )
end

"""
$(TYPEDSIGNATURES)

Compare the getters of `ocp` with the expected values (a `NamedTuple` keyed by getter
name: a getter exported by the modules of the model, or `n_dynamics_parts` for the number of pieces
of the dynamics); return the mismatches as a vector of `Issue`.
"""
function check_getters(ocp::AbstractModel, expected::NamedTuple)
    issues = Issue[]
    for (g, val) in pairs(expected)
        got = try
            _getter(ocp, g)(ocp)
        catch e
            push!(
                issues,
                Issue("$g threw $(Basics.error_text(e))"; context="check_getters"),
            )
            continue
        end
        isequal(got, val) || push!(
            issues,
            Issue(
                "$g returned $(repr(got)), expected $(repr(val))";
                context="check_getters",
            ),
        )
    end
    return issues
end

"""
$(TYPEDSIGNATURES)

Whether reopening and rebuilding `ocp` gives it back: `build(PreModel(ocp)) == ocp`
(build warnings are silenced).
"""
function check_round_trip(ocp::AbstractModel)
    ocp2 = try
        _quiet(() -> build(PreModel(ocp)))
    catch
        return false
    end
    return ocp2 == ocp && hash(ocp2) == hash(ocp)
end

_quiet(f) = with_logger(f, NullLogger())

_sample(d::Integer, a=0.5) =
    if d == 0
        nothing
    elseif d == 1
        a
    else
        fill(a, d)
    end

# Call `f!` on a view of a NaN-filled buffer, as `Stacked` does, and report rows left
# unwritten.
function _try_inplace(issues, what, f!, d, args...)
    buf = fill(NaN, d + 2)
    try_check(issues, what, () -> f!(view(buf, 2:(d + 1)), args...)) || return nothing
    bad = findall(isnan, view(buf, 2:(d + 1)))
    isempty(bad) || push!(
        issues,
        Issue(
            "$what leaves rows $bad of its buffer unwritten (or NaN)";
            context="check_conventions",
        ),
    )
    return nothing
end

function try_check(issues, what, f)
    try
        f()
    catch e
        push!(
            issues,
            Issue("$what threw $(Basics.error_text(e))"; context="check_conventions"),
        )
        return false
    end
    return true
end

"""
    sample_arguments(shape, ocp)

Arguments of a callback of shape `shape` at the sample point of `check_conventions`, as a
tuple, or `nothing` when the shape is unknown (its callbacks are then reported as not
checked). Path shape: `(t, x, u, v, e...)`; endpoint shape: `(x0, xf, v, e...)`, where
`e` are the extension arguments of `ocp`. An extension that defines a new shape adds a
method.
"""
sample_arguments(::AbstractShape, ocp::AbstractModel) = nothing
function sample_arguments(::PathShape, ocp::AbstractModel)
    s = samples(ocp)
    return (s.t, s.x, s.u, s.v, s.e...)
end
function sample_arguments(::EndpointShape, ocp::AbstractModel)
    s = samples(ocp)
    return (s.x0, s.xf, s.v, s.e...)
end
"""
    term_callback(term)

The callback of a cost term and its shape, `(f, shape)`, or `nothing` when the term type
is unknown (it is then reported as not checked). An extension that defines a term adds
a method.
"""
term_callback(::AbstractObjectiveTerm) = nothing
term_callback(t::MayerTerm) = (t.g, EndpointShape())
term_callback(t::LagrangeTerm) = (t.f0, PathShape())

"""
    block_callbacks(block)

The callbacks of a constraint block, as a vector of `(what, f!, rows, shape)`: a
description, an in-place function, the length of its buffer and its shape; empty for a
block without callbacks (boxes), `nothing` when the block type is unknown (it is then
reported as not checked). An extension that defines a block type with callbacks adds a
method, with `sample_arguments` for a new shape.
"""
block_callbacks(::AbstractConstraintBlock) = nothing
block_callbacks(::BoxBlock) = []
function block_callbacks(b::NonlinearBlock)
    k = block_kind(b)
    dimension(b) == 0 && return []
    return [(
        "$(kind_symbol(k)) constraints", block_function(b), dimension(b), signature(k)
    )]
end

"A value of the state; `a` tells apart those at several instants."
state_sample(ocp::AbstractModel, a) = _sample(state_dimension(ocp), a)

function samples(ocp::AbstractModel)
    m, q = control_dimension(ocp), variable_dimension(ocp)
    e = Tuple(_sample(dimension(a)) for a in values(extension_arguments(ocp)))
    return (
        t=0.5,
        x=state_sample(ocp, 0.5),
        u=_sample(m),
        v=_sample(q),
        x0=state_sample(ocp, 0.25),
        xf=state_sample(ocp, 0.75),
        e=e,
    )
end

function _not_checked(issues, what, hook)
    return push!(
        issues,
        Issue(
            "$what not checked: no method of TestKit.$hook for it";
            suggestion="add a method of TestKit.$hook",
            context="check_conventions",
        ),
    )
end

"""
$(TYPEDSIGNATURES)

Call every function of `ocp` once, at a sample point built with the conventions of the
specification (a scalar for an argument of dimension 1, a vector otherwise, `nothing`
for an absent argument, one sample per extension argument, buffers of the right length
passed as views), and return the problems found: a callback that throws, leaves rows of
its buffer unwritten, or a cost term that does not return a real number. The sample point
is fixed (`0.5`, and `0.25`, `0.75` for the initial and final states): a callback
undefined there is reported.

Every cost term and every constraint block is visited, through the hooks `term_callback`,
`block_callbacks` and `sample_arguments`; a term, a block or a shape that has no method
is reported as not checked, rather than skipped silently.
"""
function check_conventions(ocp::AbstractModel)
    issues = Issue[]
    path = try
        sample_arguments(PathShape(), ocp)
    catch e
        push!(
            issues,
            Issue(
                "sample arguments threw $(Basics.error_text(e))";
                context="check_conventions",
            ),
        )
        return issues
    end
    check_dynamics!(issues, ocp, path)
    for (i, term) in enumerate(terms(objective(ocp)))
        what = term_name(term, i)
        fs = _hook(issues, "term_callback of the $what", () -> term_callback(term))
        fs isa _Failed && continue
        isnothing(fs) && (_not_checked(issues, what, :term_callback); continue)
        f, shape = fs
        args = _arguments(issues, what, shape, ocp)
        isnothing(args) && continue
        try_check(
            issues,
            what,
            () -> (
                f(args...) isa Real || push!(
                    issues,
                    Issue(
                        "$what does not return a real number";
                        context="check_conventions",
                    ),
                )
            ),
        )
    end
    for block in values(constraints(ocp))
        bname = _block_name(block)
        cbs = _hook(issues, "block_callbacks of the $bname", () -> block_callbacks(block))
        cbs isa _Failed && continue
        isnothing(cbs) && (_not_checked(issues, bname, :block_callbacks); continue)
        for (what, f!, rows, shape) in cbs
            args = _arguments(issues, what, shape, ocp)
            isnothing(args) && continue
            _try_inplace(issues, what, f!, rows, args...)
        end
    end
    return issues
end

"Check the functions of the dynamics, called with the arguments `path`."
function check_dynamics!(issues, ocp::AbstractModel, path)
    _try_inplace(issues, "dynamics", dynamics(ocp), state_dimension(ocp), path...)
    parts = dynamics_parts(ocp)
    if length(parts) > 1   # a single piece is the dynamics itself, checked above
        for (rg, f!) in parts
            _try_inplace(issues, "dynamics piece on rows $rg", f!, length(rg), path...)
        end
    end
    return nothing
end

# A hook of an extension that throws is reported, and the term or block is skipped.
struct _Failed end
const _FAILED = _Failed()
function _hook(issues, what, f)
    try
        return f()
    catch e
        push!(
            issues,
            Issue("$what threw $(Basics.error_text(e))"; context="check_conventions"),
        )
        return _FAILED
    end
end

# The sample arguments of a shape, or `nothing` (with an issue) when they are unknown or
# their hook throws.
function _arguments(issues, what, shape, ocp)
    args = _hook(
        issues, "sample_arguments for the $what", () -> sample_arguments(shape, ocp)
    )
    args isa _Failed && return nothing
    isnothing(args) &&
        _not_checked(issues, "$what (shape $(nameof(typeof(shape))))", :sample_arguments)
    return args
end

term_name(::MayerTerm, i) = "Mayer cost"
term_name(::LagrangeTerm, i) = "Lagrange cost"
term_name(t::AbstractObjectiveTerm, i) = "cost term $i ($(nameof(typeof(t))))"

# The kind symbol when the block has the default layout, the type name otherwise.
function _block_name(block)
    s = try
        ":" * string(kind_symbol(block_kind(block)))
    catch
        nothing
    end
    return if isnothing(s)
        "constraint block $(nameof(typeof(block)))"
    else
        "constraints of kind $s"
    end
end

"""
$(TYPEDSIGNATURES)

Build a test problem and run every checker on it; return the issues found (empty when
the problem passes).
"""
function check_problem(tp::TestProblem)
    ocp = try
        _quiet(() -> build(tp.pre))
    catch e
        return [Issue("build threw $(Basics.error_text(e))"; context="check_problem")]
    end
    issues = check_getters(ocp, tp.expected)
    check_round_trip(ocp) || push!(
        issues,
        Issue("round trip failed: build(PreModel(ocp)) != ocp"; context="check_problem"),
    )
    append!(issues, check_conventions(ocp))
    return issues
end

# ---------------------------------------------------------------------------------------
# Exact solutions and their checker
# ---------------------------------------------------------------------------------------

# the exact solutions, with their costate and multipliers in the convention of the spec
function _exact_energy()
    ocp = _quiet(() -> build(double_integrator_energy().pre))
    return Solution(
        ocp;
        state=t -> [-1 + 3t^2 - 2t^3, 6t - 6t^2],
        control=t -> 6 - 12t,
        costate=t -> [12.0, 6 - 12t],
        objective=6.0,
        successful=true,
        multipliers=(boundary=[12.0, 6.0, -12.0, 6.0],),
    )
end

function _exact_time()
    ocp = _quiet(() -> build(double_integrator_time().pre))
    x(t) = t ≤ 1 ? [-1 + t^2 / 2, t] : [-1 / 2 + 2(t - 1) - (t^2 - 1) / 2, 2 - t]
    return Solution(
        ocp;
        state=x,
        control=t -> t < 1 ? 1.0 : -1.0,
        variable=2.0,
        costate=t -> [1.0, 1 - t],
        objective=2.0,
        successful=true,
        multipliers=(
            boundary=[1.0, 1.0, -1.0, 1.0],
            control=t -> 1 - t,
            variable=0,         # tf = 2 is above its bound
        ),
    )
end

function _exact_linear_max()
    ocp = _quiet(() -> build(linear_max().pre))
    return Solution(
        ocp;
        state=t -> float(t),
        control=t -> 1.0,
        costate=t -> 1.0,
        objective=1.0,
        successful=true,
        multipliers=(boundary=1.0, control=t -> 1.0),
    )
end

const _EXACT = (
    double_integrator_energy=_exact_energy,
    double_integrator_time=_exact_time,
    linear_max=_exact_linear_max,
)

"""
$(TYPEDSIGNATURES)

The names of the test problems with an exact solution.
"""
exact_solutions() = collect(keys(_EXACT))

"""
$(TYPEDSIGNATURES)

The exact solution of the test problem `name`, with its costate and the multipliers of
its constraints, in the conventions of the specification: a `Solution` of functions of
the time. `double_integrator_time` has a switch at ``t = 1``, where its control and the
derivative of its state jump: check it on a grid that does not come near 1.
"""
function exact_solution(name::Symbol)
    haskey(_EXACT, name) || throw(
        IncorrectArgument(
            "no exact solution for :$name";
            suggestion="see TestKit.exact_solutions()",
            context="TestKit.exact_solution",
        ),
    )
    return _EXACT[name]()
end

# ---------------------------------------------------------------------------------------
# Differences: each comes with the size of its terms, to which the errors are relative, and
# with a bound of its rounding errors, which are not errors of the solution

const _ROUNDING = 32 * eps(Float64)

_vec(a) = a isa Number ? [a] : vec(collect(a))
_maxabs(a) = maximum(abs, _vec(a); init=0.0)
_array(x) = x isa Number ? [x] : x
_eltype(::Nothing) = Bool
_eltype(a::Number) = typeof(a)
_eltype(a) = eltype(a)

# the error of a residual, relative to the size of its terms
function _relative(residual, noise, size, unit=1.0)
    return max(_maxabs(residual) - noise, 0.0) / (unit + size)
end

_shifted(x::Number, i, e) = x + e
_shifted(x, i, e) = (y=copy(x); y[i] += e; y)

# The gradient at x of the real function sum(F(x)), F giving the vector of its terms, by
# central differences; in a complex argument, ∂/∂Re x + i ∂/∂Im x. The steps follow the
# scale of a component, `scales[i]` (1 by default) or |x[i]|: the largest first, then the
# smallest, until halving the step does not change the result.
# `nothing` when x is at the edge of the domain of F (a `DomainError` for every step).
function _gradient(F, x; scales=nothing)
    x = x isa Number ? float(x) : float.(x)
    E = _eltype(x)
    value = zeros(E, length(x))
    size, noise = 0.0, 0.0
    total = sum(abs, F(x); init=0.0)
    for i in eachindex(value), direction in (E <: Complex ? (1, im) : (1,))
        function difference(h)
            a, b = x[i] + h * direction, x[i] - h * direction
            return (F(_shifted(x, i, h * direction)) .- F(_shifted(x, i, -h * direction))) ./
                   abs(a - b)
        end
        a = Float64(abs(x[i]))
        scale = scales === nothing ? 1.0 : scales[i]
        best = nothing
        for ℓ in sort!(unique!(filter!(>(0), [a, scale])); rev=true)
            h = cbrt(eps(Float64)) * ℓ
            x[i] + h * direction == x[i] && continue
            d, half = try
                difference(h), difference(h / 2)
            catch e
                e isa DomainError || rethrow()
                continue
            end
            δ, n = _maxabs(d .- half), _ROUNDING * total / h
            δ = isnan(δ) ? Inf : δ
            if best === nothing || δ + n < best.δ + best.n
                best = (; d, δ, n)
            end
            δ ≤ n + 1e-7 * (1 + _maxabs(d)) && break
        end
        best === nothing && return nothing
        value[i] += direction * sum(best.d; init=0.0)
        size = max(size, _maxabs(best.d))
        noise = max(noise, best.n)
    end
    return (; value, size, noise)
end

# The step of the differences in time follows the horizon. It is a power of 2, so that the
# times of the differences are exact, and not below the spacing of the floats at the ends.
function _time_step(t0, tf)
    T = Float64(tf - t0)
    h = 2.0^round(Int, log2(3e-5 * T))
    return min(max(h, 64 * eps(Float64(max(abs(t0), abs(tf))))), T / 8)
end

# The points, in steps from t, and the coefficients of the differences of order 4 in time:
# central, or one-sided near an end.
function _stencil(t, t0, tf, h)
    t - 2h < t0 && return ((0, 1, 2, 3, 4), (-25, 48, -36, 16, -3))
    t + 2h > tf && return ((0, -1, -2, -3, -4), (25, -48, 36, -16, 3))
    return ((-2, -1, 1, 2), (1, -8, 8, -1))
end

function _time_derivative(F, t, (ks, cs), h, tmax)
    ys = [_vec(F(t + k * h)) for k in ks]
    value = sum(c .* y for (c, y) in zip(cs, ys)) ./ 12h
    noise = (_ROUNDING * maximum(_maxabs, ys) + 4 * eps(Float64(tmax)) * _maxabs(value)) / h
    return value, noise
end

# The integral of f, with values in a vector, over the intervals between the nodes, and an
# estimate of its error: Gauss rules on halves of the intervals until they agree up to tol.
function _integral(f, nodes, tol)
    evaluations = Ref(0)
    function rule(a, b)
        evaluations[] += 3
        m, d = (a + b) / 2, (b - a) / 2 * sqrt(3 / 5)
        return (b - a) / 18 .* (5 .* f(m - d) .+ 8 .* f(m) .+ 5 .* f(m + d))
    end
    function refined(a, b, whole)
        m = (a + b) / 2
        left, right = rule(a, m), rule(m, b)
        err = _maxabs(left .+ right .- whole)
        (err ≤ tol || evaluations[] > 20_000 || !(a < m < b)) && return left .+ right, err
        (l, el), (r, er) = refined(a, m, left), refined(m, b, right)
        return l .+ r, el + er
    end
    parts = [refined(a, b, rule(a, b)) for (a, b) in zip(nodes, Iterators.drop(nodes, 1))]
    return sum(first, parts), sum(last, parts)
end

"""
$(TYPEDSIGNATURES)

The initial value of the state when it is a datum of the problem, and not given by a
constraint; `nothing` by default. `check_solution` compares the state with it, and checks
no transversality condition at the initial time.

**Domain interface** (hook): a domain whose model holds the initial value adds a method.
"""
known_initial_state(::AbstractModel) = nothing

# The side c ≥ 0 of a row to which its multiplier y belongs, with the non-negative multiplier
# of that side: y itself for one finite bound; for two, |y| at the upper bound when y ≥ 0 and
# at the lower one otherwise. `nothing` for a row without a finite bound.
function _side(y, c, lb, ub)
    if isfinite(lb) && isfinite(ub)
        return y < 0 ? (-y, c - lb) : (y, ub - c)
    end
    isfinite(lb) && return (y, c - lb)
    isfinite(ub) && return (y, ub - c)
    return nothing
end

# the terms of a constraint in H or G, with its multipliers y, at its rows `keep`
function _constraint_terms(e, c, y)
    c, y = _vec(c), _vec(y)
    out = Float64[]
    for i in e.keep
        side = _side(y[i], c[i], e.lb[i], e.ub[i])
        side === nothing || push!(out, side[1] * side[2])
    end
    return out
end

_at(m, t) = m isa AbstractTrajectory ? m(t) : m

# what cannot be checked without the multipliers of a kind: a box bears on one argument, and
# another constraint may depend on all of them
function _conditions_of(kind, along)
    kind isa AbstractBoxKind ||
        return along ? (:costate, :control, :variable) : (:ends, :variable)
    a = box_argument(kind)
    return a === :state ? (:costate,) : (a,)
end
const _CONDITIONS = (
    costate="the costate equation",
    control="the stationarity in the control",
    ends="the transversality",
    variable="the condition on the variable",
)

"""
$(TYPEDSIGNATURES)

Check a solution against the necessary conditions of the maximum principle, in the
conventions of the specification, at the points of `grid` (by default, the grid of the
state), by finite differences:

1. the dynamics, and the initial state when it is a datum of the problem;
2. the costate equation ``p' = -\\partial H/\\partial x``;
3. the stationarity ``\\partial H/\\partial u = 0``, the multipliers of the control boxes
   included (not the maximisation itself);
4. the transversality conditions ``p(t_f) = \\partial G/\\partial x_f`` and
   ``p(t_0) = -\\partial G/\\partial x_0``;
5. for each component ``v_k`` of the variable,
   ``\\partial G/\\partial v_k + \\int_{t_0}^{t_f} \\partial H/\\partial v_k\\,\\mathrm{d}t = 0``,
   with the term ``+H(t_f)`` when ``v_k`` is the final time, and ``-H(t_0)`` when it is the
   initial time;
6. the sign of the multipliers of the rows with one finite bound, the complementarity
   (with two finite bounds, at the bound that the sign of the multiplier gives), and that
   ``p^0``, the costate and the multipliers are not all zero;
7. the constraints.

For a complex state, the inner product is ``\\mathrm{Re}\\,\\mathrm{tr}(p^* f)`` and the
gradients are those of the specification.

Returns the issues found, empty when the solution passes: one per condition that fails, at
its worst point, and one per condition that could not be checked ("not checked"). The errors
are compared with `tol`. They are relative to the size of the terms of the condition
(one plus the largest; in conditions 1 and 2, ``1/(t_f - t_0)`` plus the largest when the
horizon is longer than 1), except for the initial state, the signs of the multipliers and the
constraints, where they are absolute.

Conditions 2 to 6 need the costate, and are left out without it. They also need the
multipliers: when those of a kind were not given, the conditions that depend on them are
reported as not checked; for a kind whose multipliers are zero, give `(kind = 0,)` to
`Solution`. The jump of the costate at an interior time point is reported as not checked when
a constraint is there.

The step of the differences in time is a small part of ``t_f - t_0`` (about 3e-5), and the
differences are one-sided near the ends. At ``t_0`` and ``t_f``, conditions 1 and 2 are left
out for sampled values, whose slope there is that of the middle of a segment, and so is a
condition whose differences leave the domain of a function (a `DomainError`, as for
``\\sqrt{x}`` at 0); elsewhere, the latter is reported as not checked. A point of the grid at a jump of the control, or
closer to it than two steps, fails: choose a grid that avoids it. A point outside
``[t_0, t_f]``, and a `tol` that is not a positive number, are errors.

Two things are not seen: the objective reported by the producer is not compared with the cost
of the trajectory, and a jump of the costate between two points of the grid is missed, so that
a finer grid is a stronger check.

Usable by any producer, to test its solutions on the problems of `exact_solutions`.
"""
function check_solution(sol::AbstractSolution; grid=nothing, tol=1e-6)
    (tol isa Real && tol > 0) || throw(       # NaN is not positive
        IncorrectArgument(
            "the tolerance must be a positive number";
            got="tol = $tol",
            suggestion="give a positive tolerance, as 1e-6",
            context="check_solution",
        ),
    )
    check_grid(sol, grid, "check_solution")
    issues = Issue[]
    report(msg; suggestion=nothing) =
        push!(issues, Issue(msg; suggestion, context="check_solution"))
    ocp = model(sol)::AbstractModel
    isempty(extension_arguments(ocp)) ||
        (report("not checked: the model has extension arguments"); return issues)
    g = grid === nothing ? time_grid(sol) : grid
    g === nothing && (
        report(
            "not checked: no grid"; suggestion="give one: check_solution(sol; grid = …)"
        );
        return issues
    )
    t0, tf = initial_time(sol), final_time(sol)
    U, v = control(sol), variable(sol)
    u_at(t) = U === nothing ? nothing : U(t)
    p0 = costate_normalisation(sol)
    # a complex state can be given with real values
    number(y) = is_complex(ocp.state) ? complex(y) : y
    X(t) = number(state(sol)(t))
    P = costate(sol) === nothing ? nothing : t -> number(costate(sol)(t))
    points = interior_points(times(ocp))
    interior = [float(time_value(p, v)) for p in points]
    f! = dynamics(ocp)
    function f(t, x, u, v)
        dx = zeros(float(promote_type(map(_eltype, (t, x, u, v))...)), size(_array(x)))
        f!(dx, t, x, u, v)
        return dx
    end
    # the terms of the cost, in H or in G
    x0, xf, u0 = X(t0), X(tf), u_at(t0)
    unused(nm) = throw(PreconditionError("a cost has no time point"))
    running, final = [], []
    for (i, term) in enumerate(terms(objective(ocp)))
        c = term_callback(term)
        if c !== nothing && arguments_along(c[2], t0, x0, u0, v) !== nothing
            push!(running, c)
        elseif c !== nothing &&
            arguments_at_ends(c[2], nothing, x0, xf, v, unused) !== nothing
            push!(final, c)
        else
            report("the $(term_name(term, i)) is not checked: its shape is not known")
        end
    end
    # the constraints, by shape, each row once; the conditions that lack multipliers
    path, ends = [], []
    unknown, reported = Set{Symbol}(), Set{Symbol}()
    seen = Set{Tuple{Symbol,Int}}()
    for l in constraint_labels(ocp)
        d = constraint(ocp, l)
        k = declaration_kind(d)
        kind = kind_symbol(k)
        shape = argument_shape(k)
        # the state at a time point: the final one, or an interior one
        inside, outside = Ref(false), Ref(false)
        function at(nm, b)
            τ = point_time(sol, nm)
            τ === nothing && (outside[]=true; return b)
            # another time point may be at the final time
            abs(τ - tf) ≤ 8 * eps(max(1.0, abs(tf))) && return b
            inside[] = true
            return X(τ)
        end
        along = shape !== nothing && arguments_along(shape, t0, x0, u0, v) !== nothing
        ending =
            shape !== nothing &&
            arguments_at_ends(shape, d, x0, xf, v, nm -> at(nm, xf)) !== nothing
        if !(along || ending)
            report("constraint :$l not checked: its callbacks have another shape")
            continue
        end
        if outside[]        # its violation is infinite, reported with the constraints
            report("the time point of :$l is outside [t0, tf] = [$t0, $tf]")
            continue
        end
        inside[] && report(
            "the jump of the costate at the time point of :$l is not checked";
            suggestion="p(τ⁺) - p(τ⁻) = -∂(ν d)/∂x(τ)",
        )
        if !has_multipliers(sol, kind)
            P === nothing && continue
            lost = filter(_conditions_of(k, along)) do c
                return (c !== :variable || v !== nothing) &&
                       (c !== :control || U !== nothing)
            end
            union!(unknown, lost)
            kind in reported && continue
            push!(reported, kind)
            report(
                "the multipliers of :$kind were not given: " *
                join((_CONDITIONS[c] for c in lost), ", ", " and ") *
                " not checked";
                suggestion="give them to Solution, or multipliers = ($kind = 0, …) when " *
                           "they are zero",
            )
            continue
        end
        r = rows(constraint_block(ocp, kind), l)
        keep = [i for (i, row) in enumerate(r) if !((kind, row) in seen)]
        foreach(row -> push!(seen, (kind, row)), r)
        lb, ub = constraint_bounds(ocp, l)
        F = constraint_function(ocp, l)
        c = if along
            (t, x, u, v) -> F(arguments_along(shape, t, x, u, v)...)
        else
            (a, b, v) -> F(arguments_at_ends(shape, d, a, b, v, nm -> at(nm, b))...)
        end
        push!(
            along ? path : ends,
            (label=l, c=c, lb=lb, ub=ub, m=multiplier(sol, l), keep=keep),
        )
    end
    # the worst error of each condition: (error, where)
    worst = Dict{String,Tuple{Float64,String}}()
    function note(what, err, at)
        e = isnan(err) ? Inf : err      # a NaN fails
        e > get(worst, what, (0.0, ""))[1] && (worst[what] = (e, at))
        return nothing
    end
    largest = Ref(0.0)                  # of the costate and of the multipliers
    function multipliers_at(e, c, y, at)
        c, y = _vec(c), _vec(y)
        largest[] = max(largest[], _maxabs(y))
        for i in e.keep
            e.lb[i] == e.ub[i] && continue      # an equality: no sign, no side
            side = _side(y[i], c[i], e.lb[i], e.ub[i])
            side === nothing && continue
            μ, gap = side       # μ is negative, or NaN, for a wrong multiplier only
            note("the sign of the multipliers of :$(e.label)", max(-μ, 0.0), at)
            note("the complementarity of :$(e.label)", abs(μ * gap) / (1 + abs(μ)), at)
        end
    end
    # the terms of H and of G
    function H(t, x, u, v, p, mvs)
        out = Float64[p0 * l(arguments_along(sh, t, x, u, v)...) for (l, sh) in running]
        append!(out, (real(conj(a) * b) for (a, b) in zip(_vec(p), _vec(f(t, x, u, v)))))
        foreach(
            (e, mv) -> append!(out, _constraint_terms(e, e.c(t, x, u, v), mv)), path, mvs
        )
        return out
    end
    function G(a, b, v)
        out = Float64[
            p0 * g(arguments_at_ends(sh, nothing, a, b, v, unused)...) for (g, sh) in final
        ]
        foreach(e -> append!(out, _constraint_terms(e, e.c(a, b, v), e.m)), ends)
        return out
    end
    path_multipliers(t) = [_at(e.m, t) for e in path]

    # conditions along the solution
    h, tmax = _time_step(t0, tf), max(abs(t0), abs(tf))
    # the conditions that a point does not allow to check, with the points other than t0 and tf
    checked, skipped = Set{String}(), Dict{String,Vector{String}}()
    function skip(what, t)
        ts = get!(skipped, what, String[])
        t0 < t < tf && push!(ts, "t = $t")
        return nothing
    end
    function check(what, err, t)
        push!(checked, what)
        return note(what, err, "t = $t")
    end
    # near an end, the slope of sampled values is that of the middle of the last segment
    sampled(Y) = time_grid(Y) !== nothing
    differences = 0
    # on a long horizon, derivatives in time are small: their unit is 1 / (tf - t0)
    unit = min(1.0, 1 / Float64(tf - t0))
    for t in g
        x, u, mvs = X(t), u_at(t), path_multipliers(t)
        for (e, mv) in zip(path, mvs)
            multipliers_at(e, e.c(t, x, u, v), mv, "t = $t")
        end
        P === nothing || (largest[] = max(largest[], _maxabs(P(t))))
        s = clamp(t, t0, tf)
        stencil = _stencil(s, t0, tf, h)
        near = extrema(first(stencil)) .* h .+ s
        any(τ -> near[1] - h ≤ τ ≤ near[2] + h, interior) && continue # the costate may jump
        differences += 1
        one_sided = first(stencil)[1] == 0
        if one_sided && sampled(state(sol))
            skip("the dynamics", s)
        else
            dx, noise = _time_derivative(X, s, stencil, h, tmax)
            fx = _vec(f(t, x, u, v))
            check("the dynamics", _relative(dx - fx, noise, _maxabs(fx), unit), t)
        end
        P === nothing && continue
        p = P(t)
        if :costate ∉ unknown
            what = "the costate equation"
            Hx = if one_sided && sampled(costate(sol))
                nothing
            else
                _gradient(y -> H(t, y, u, v, p, mvs), x)
            end
            if Hx === nothing
                skip(what, s)
            else
                dp, noise = _time_derivative(P, s, stencil, h, tmax)
                check(what, _relative(dp + Hx.value, noise + Hx.noise, Hx.size, unit), t)
            end
        end
        if U !== nothing && :control ∉ unknown
            what = "the stationarity in the control"
            Hu = _gradient(w -> H(t, x, w, v, p, mvs), u)
            if Hu === nothing
                skip(what, s)
            else
                check(what, _relative(Hu.value, Hu.noise, Hu.size), t)
            end
        end
    end
    for (what, ts) in sort!(collect(skipped); by=first)
        if !isempty(ts)
            report(
                "$what is not checked at $(first(ts)): no differences there";
                suggestion="the state or the control is at the edge of the domain of a function",
            )
        elseif what ∉ checked
            report(
                "$what is not checked: it cannot be at t0 nor at tf";
                suggestion="give a grid with points between them",
            )
        end
    end
    differences == 0 && report(
        "the dynamics and the conditions along the solution are not checked: no point of " *
        "the grid" *
        (isempty(interior) ? "" : " away from the interior time points");
        suggestion="give a grid with points in [t0, tf] = [$t0, $tf]",
    )

    # endpoint conditions
    edge(what) = report(
        "$what is not checked: no differences there";
        suggestion="the solution is at the edge of the domain of a function",
    )
    E = known_initial_state(ocp)
    E === nothing || note("the initial state", _maxabs(_vec(x0) - _vec(E)), "t0")
    for e in ends
        multipliers_at(e, e.c(x0, xf, v), e.m, "the endpoints")
    end
    if P !== nothing && :ends ∉ unknown
        Gf = _gradient(b -> G(x0, b, v), xf)
        if Gf === nothing
            edge("the transversality at tf")
        else
            note(
                "the transversality at tf",
                _relative(_vec(P(tf)) - Gf.value, Gf.noise, Gf.size),
                "tf",
            )
        end
        # no condition when the initial value is a datum
        if E === nothing
            G0 = _gradient(a -> G(a, xf, v), x0)
            if G0 === nothing
                edge("the transversality at t0")
            else
                note(
                    "the transversality at t0",
                    _relative(_vec(P(t0)) + G0.value, G0.noise, G0.size),
                    "t0",
                )
            end
        end
    end

    # the condition on each component of the variable
    if P !== nothing && v !== nothing && :variable ∉ unknown
        T = Float64(tf - t0)
        # a free time has the scale of the horizon
        scales = ones(length(v))
        has_free_initial_time(ocp) && (scales[initial_time_index(ocp)] = T)
        has_free_final_time(ocp) && (scales[final_time_index(ocp)] = T)
        Gv = _gradient(w -> G(x0, xf, w), v; scales)
        Gv === nothing && edge("the condition on the variable")
        Gv = something(Gv, (value=zeros(length(v)), size=0.0, noise=Inf))
        H_at(t, w) = H(t, X(t), u_at(t), w, P(t), path_multipliers(t))
        function Hv(t)      # NaN where there is no difference, then "not checked"
            G_t = _gradient(w -> H_at(t, w), v; scales)
            return something(G_t, (value=fill(NaN, length(v)), size=0.0, noise=0.0))
        end
        nodes = sort!(unique!(Float64[t0; clamp.(g, t0, tf); tf; interior]))
        filter!(t -> t0 ≤ t ≤ tf, nodes)
        samples_v = [Hv(t) for t in [nodes; (nodes[1:(end - 1)] .+ nodes[2:end]) ./ 2]]
        noise_v = T * maximum(s.noise for s in samples_v)
        size_v = T * maximum(s.size for s in samples_v)
        # most often, H does not depend on the variable
        integral, err = if all(s -> _maxabs(s.value) ≤ s.noise, samples_v)
            zeros(length(v)), 0.0
        else
            _integral(t -> Hv(t).value, nodes, 0.1 * tol * (1 + size_v) / length(nodes))
        end
        for k in eachindex(integral)
            name_k = variable_components(ocp)[k]
            if any(p -> is_free(p) && time_index(p) == k, points)
                report("the condition on $name_k, an interior time point, is not checked")
                continue
            end
            residual, size_k, noise_k = Gv.value[k] + integral[k],
            max(Gv.size, size_v),
            Gv.noise + noise_v
            for (free, index, t, sign) in (
                (has_free_initial_time(ocp), initial_time_index, t0, -1),
                (has_free_final_time(ocp), final_time_index, tf, 1),
            )
                free && index(ocp) == k || continue
                Ht = H_at(t, v)
                residual += sign * sum(Ht)
                size_k = max(size_k, _maxabs(Ht))
                noise_k += _ROUNDING * sum(abs, Ht)
            end
            if !(err ≤ tol * (1 + size_k))      # or NaN
                report(
                    "the condition on $name_k is not checked: the integral of ∂H/∂$name_k " *
                    "is known up to $err";
                    suggestion="give a finer grid, with the times of the jumps",
                )
            else
                note(
                    "the condition on the variable",
                    _relative(residual, noise_k, size_k),
                    "the component $name_k",
                )
            end
        end
    end

    P !== nothing &&
        p0 == 0 &&
        largest[] ≤ tol &&
        report(
            "p⁰, the costate and the multipliers are all zero";
            suggestion="the conditions hold for any trajectory then: give a costate that is not " *
                       "zero, or p⁰ = $(criterion(ocp) === :max ? 1 : -1)",
        )
    viol = computed_violation(sol; grid=g)      # the constraints that can be computed
    note("the constraints", viol, "the grid")
    for (what, (err, at)) in sort!(collect(worst); by=first)
        err > tol && report("$what fails at $at, by $err"; suggestion="tolerance $tol")
    end
    return issues
end

end # module
