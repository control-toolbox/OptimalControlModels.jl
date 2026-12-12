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
using ..Times: interior_points, time_value
using ..Solutions
using ..Solutions: argument_shape, arguments_along, arguments_at_ends, point_time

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
    definition!(pre, :(
        begin
            t ∈ [1, 3], time
            x ∈ R, state
            u ∈ R, control
        end
    ))
    return TestProblem(
        :nonautonomous,
        pre,
        (
            initial_time=1.0,
            final_time=3.0,
            is_autonomous=false,
            is_nonautonomous=true,
            has_abstract_definition=true,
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
                Issue("$g threw $(sprint(showerror, e))"; context="check_getters"),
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
            Issue("$what threw $(sprint(showerror, e))"; context="check_conventions"),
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
                "sample arguments threw $(sprint(showerror, e))";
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
            Issue("$what threw $(sprint(showerror, e))"; context="check_conventions"),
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
        return [Issue("build threw $(sprint(showerror, e))"; context="check_problem")]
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
        multipliers=(boundary=(equality=[-12.0, -6.0, 12.0, -6.0],),),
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
            boundary=(equality=[-1.0, -1.0, 1.0, -1.0],),
            control=(lower=t -> max(t - 1, 0.0), upper=t -> max(1 - t, 0.0)),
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
        multipliers=(boundary=(equality=-1.0,), control=(upper=t -> 1.0,)),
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

# a step of central differences, and the differences
_step(a) = cbrt(eps(Float64)) * max(1.0, abs(a))
_vec(a) = a isa Number ? [a] : vec(collect(a))
_maxabs(a) = maximum(abs, _vec(a); init=0.0)
# the real inner product, Re tr(a* b) for complex arrays
_inner(a, b) = sum(real(conj(x) * y) for (x, y) in zip(_vec(a), _vec(b)); init=0.0)
# the gradient of a real function; in a complex argument, ∂/∂Re x + i ∂/∂Im x
function _gradient(F, x)
    x isa Number && (h=_step(x); return (F(x + h) - F(x - h)) / 2h)
    x = float.(x)
    return map(eachindex(x)) do i
        h = _step(x[i])
        e = zero(x)
        e[i] = h
        d = (F(x + e) - F(x - e)) / 2h
        eltype(x) <: Complex || return d
        e[i] = im * h
        return d + im * (F(x + e) - F(x - e)) / 2h
    end
end

"""
$(TYPEDSIGNATURES)

The initial value of the state when it is a datum of the problem, and not given by a
constraint; `nothing` by default. `check_solution` compares the state with it, and checks
no transversality condition at the initial time.

**Domain interface** (hook): a domain whose model holds the initial value adds a method.
"""
known_initial_state(::AbstractModel) = nothing

# the terms of a constraint in H or G: multipliers mv = (lower, upper, equality) at the
# rows `keep` of the constraint
function _term(c, lb, ub, mv, keep)
    c, l, u, e = _vec(c), _vec(mv.lower), _vec(mv.upper), _vec(mv.equality)
    s = 0.0
    for i in keep
        isfinite(lb[i]) && (s += l[i] * (c[i] - lb[i]))
        isfinite(ub[i]) && (s += u[i] * (ub[i] - c[i]))
        lb[i] == ub[i] && (s += e[i] * (c[i] - lb[i]))
    end
    return s
end

_zeros(r) = (lower=zeros(r), upper=zeros(r), equality=zeros(r))
_at(m::NamedTuple, t) = map(p -> p isa AbstractTrajectory ? p(t) : p, m)

"""
$(TYPEDSIGNATURES)

Check a solution against the necessary conditions of the maximum principle, in the
conventions of the specification, at the points of `grid` (by default, the grid of the
state), by central differences: the dynamics, the costate equation
``p' = -\\partial H/\\partial x``, the stationarity ``\\partial H/\\partial u = 0``
(the multipliers of the control boxes included), the signs of the multipliers of the
inequalities and the complementarity, the transversality conditions
``p(t_f) = \\partial G/\\partial x_f`` and ``p(t_0) = -\\partial G/\\partial x_0``, and the
constraints. For a complex state, the inner product is
``\\mathrm{Re}\\,\\mathrm{tr}(p^* f)`` and the gradients are those of the specification. The
conditions on the costate are checked only when the solution has one; the conditions on free times and on the variable are not checked, nor is the jump of the
costate at an interior time point (reported as not checked when a constraint is there). A
point closer to ``t_0``, ``t_f`` or an interior time point than the step of the differences
is skipped for the derivatives in time. Returns the issues found, one per condition at its
worst point (empty when the solution passes), with the tolerance `tol` on errors relative to
the size of the terms.
Usable by any producer, to test its solutions on the problems of `exact_solutions`.
"""
function check_solution(sol::AbstractSolution; grid=nothing, tol=1e-6)
    issues = Issue[]
    report(reason; suggestion="") =
        push!(issues, Issue(reason; suggestion=suggestion, context="check_solution"))
    ocp = model(sol)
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
    p0 = costate_normalisation(sol)
    # a complex state can be given with real values
    number(y) = is_complex(ocp.state) ? complex(y) : y
    X(t) = number(state(sol)(t))
    P = costate(sol) === nothing ? nothing : t -> number(costate(sol)(t))
    interior = [float(time_value(p, v)) for p in interior_points(times(ocp))]
    f! = dynamics(ocp)
    function f(t, x, u)
        dx = zeros(float(promote_type(map(_eltype, (t, x, u, v))...)), size(_array(x)))
        f!(dx, t, x, u, v)
        return x isa Number ? dx[1] : dx
    end
    # the terms of the cost, in H or in G
    x0, xf = X(t0), X(tf)
    u0 = U === nothing ? nothing : U(t0)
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
    # the constraints, by shape, each row once
    path, ends = [], []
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
        r = rows(constraint_block(ocp, kind), l)
        keep = [i for (i, row) in enumerate(r) if !((kind, row) in seen)]
        foreach(row -> push!(seen, (kind, row)), r)
        lb, ub = constraint_bounds(ocp, l)
        m = has_multipliers(sol, kind) ? multiplier(sol, l) : _zeros(length(r))
        F = constraint_function(ocp, l)
        c = if along
            (t, x, u) -> F(arguments_along(shape, t, x, u, v)...)
        else
            (a, b) -> F(arguments_at_ends(shape, d, a, b, v, nm -> at(nm, b))...)
        end
        push!(along ? path : ends, (label=l, c=c, lb=lb, ub=ub, m=m, keep=keep))
    end
    # the worst error of each condition: (error, where)
    worst = Dict{String,Tuple{Float64,String}}()
    function note(what, err, at)
        e = isnan(err) ? Inf : err      # a NaN fails
        e > get(worst, what, (0.0, ""))[1] && (worst[what] = (e, at))
        return nothing
    end
    function multipliers_at(e, c, mv, at)
        for i in e.keep
            l, u, q = _vec(mv.lower)[i], _vec(mv.upper)[i], _vec(c)[i]
            note("the sign of the multipliers of :$(e.label)", max(-l, -u, 0.0), at)
            isfinite(e.lb[i]) && note(
                "the complementarity of :$(e.label)",
                abs(l * (q - e.lb[i])) / (1 + abs(l)),
                at,
            )
            isfinite(e.ub[i]) && note(
                "the complementarity of :$(e.label)",
                abs(u * (e.ub[i] - q)) / (1 + abs(u)),
                at,
            )
        end
    end
    H(t, x, u, p, mvs) =
        p0 * sum((l(arguments_along(sh, t, x, u, v)...) for (l, sh) in running); init=0.0) +
        _inner(p, f(t, x, u)) +
        sum(
            (_term(e.c(t, x, u), e.lb, e.ub, mv, e.keep) for (e, mv) in zip(path, mvs));
            init=0.0,
        )
    for t in g
        x, u = X(t), U === nothing ? nothing : U(t)
        mvs = [_at(e.m, t) for e in path]
        for (e, mv) in zip(path, mvs)
            multipliers_at(e, e.c(t, x, u), mv, "t = $t")
        end
        h = _step(t)
        (t - h ≥ t0 && t + h ≤ tf) || continue
        any(τ -> abs(t - τ) ≤ h, interior) && continue      # the costate may jump
        dx, fx = (X(t + h) - X(t - h)) / 2h, f(t, x, u)
        note("the dynamics", _maxabs(_vec(dx) - _vec(fx)) / (1 + _maxabs(fx)), "t = $t")
        P === nothing && continue
        p = P(t)
        dp = (P(t + h) - P(t - h)) / 2h
        Hx = _gradient(y -> H(t, y, u, p, mvs), x)
        note(
            "the costate equation",
            _maxabs(_vec(dp) + _vec(Hx)) / (1 + _maxabs(Hx)),
            "t = $t",
        )
        U === nothing && continue
        Hu = _gradient(w -> H(t, x, w, p, mvs), u)
        note("the stationarity in the control", _maxabs(Hu), "t = $t")
    end
    # endpoint conditions
    E = known_initial_state(ocp)
    E === nothing || note("the initial state", _maxabs(_vec(x0) - _vec(E)), "t0")
    for e in ends
        multipliers_at(e, e.c(x0, xf), e.m, "the endpoints")
    end
    if P !== nothing
        G(a, b) =
            p0 * sum(
                (
                    g(arguments_at_ends(sh, nothing, a, b, v, unused)...) for
                    (g, sh) in final
                );
                init=0.0,
            ) + sum((_term(e.c(a, b), e.lb, e.ub, e.m, e.keep) for e in ends); init=0.0)
        Gf = _gradient(b -> G(x0, b), xf)
        note(
            "the transversality at tf",
            _maxabs(_vec(P(tf)) - _vec(Gf)) / (1 + _maxabs(Gf)),
            "tf",
        )
        # no condition when the initial value is a datum
        if E === nothing
            G0 = _gradient(a -> G(a, xf), x0)
            note(
                "the transversality at t0",
                _maxabs(_vec(P(t0)) + _vec(G0)) / (1 + _maxabs(G0)),
                "t0",
            )
        end
    end
    viol = constraints_violation(sol; grid=g)   # the constraints that can be computed
    note("the constraints", viol, "the grid")
    for (what, (err, at)) in sort!(collect(worst); by=first)
        err > tol && report("$what fails at $at, by $err"; suggestion="tolerance $tol")
    end
    return issues
end

_array(x) = x isa Number ? [x] : x
_eltype(::Nothing) = Bool
_eltype(a::Number) = typeof(a)
_eltype(a) = eltype(a)

end # module
