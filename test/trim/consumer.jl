# What a program compiled with `juliac --trim=safe` can do with OptimalControlModels (rule
# "Static reading" of AGENTS.md): read a model, call its functions, change its numbers, build
# and read a solution, meet an error. The workflow "Trim" compiles this file, runs it,
# and compares its text with that of `julia`; it is also a correct program under `julia`:
#   julia --project test/trim/consumer.jl
# The models are constants: they are built when the program is compiled, with `@def` or the
# functional API. A getter added to the package is added here in the same pull request.

using OptimalControlModels
using OptimalControlModels.Quantum
using LinearAlgebra: I

const FAILED = Ref(0)

# `Core.stdout`: its type is known to the compiler
function check(what::String, ok::Bool)
    ok || (FAILED[] += 1)
    println(Core.stdout, ok ? "ok      " : "FAILED  ", what)
    return nothing
end

# ---------------------------------------------------------------------------------------
# A problem with the five kinds of constraints, written with `@def`
# ---------------------------------------------------------------------------------------

const OCP = @def begin
    tf ∈ R, variable
    t ∈ [0, tf], time
    x = (r, s) ∈ R², state
    u ∈ R, control
    ẋ(t) == [s(t), u(t) - 1 / r(t)^2]
    r(t) ≥ 0.5, (r_min)
    -1 ≤ u(t) ≤ 1, (u_box)
    0.1 ≤ tf ≤ 4, (tf_box)
    r(t) + u(t)^2 ≤ 8, (mixed)
    x(0) == [1, 0], (start)
    r(tf)^2 + s(tf)^2 ≥ 4, (stop)
    tf + ∫(0.5 * u(t)^2) → min
end

function read_model()
    check("dimensions", state_dimension(OCP) == 2 && control_dimension(OCP) == 1)
    check("names", state_name(OCP) == "x" && state_components(OCP)[2] == "s")
    check(
        "times",
        initial_time(OCP) == 0 && final_time(OCP, 2.0) == 2 && !has_fixed_final_time(OCP),
    )
    check(
        "criterion",
        criterion(OCP) === :min && has_mayer_cost(OCP) && has_lagrange_cost(OCP),
    )
    check("dependence", is_autonomous(OCP) && has_control(OCP))
    check("labels", length(constraint_labels(OCP)) == 6 && has_constraints(OCP, :path))
    check(
        "bounds",
        constraint_bounds(OCP, :mixed)[2][1] == 8 &&
            constraint_rows(OCP, :stop)[1] === :boundary,
    )
    check("block", upper_bounds(constraint_block(OCP, :control))[1] == 1)
    check("display", string(OCP) == "Model(n = 2, m = 1, q = 1, 6 constraints)")
    return nothing
end

function call_functions()
    x, u, v = [2.0, 0.5], 0.5, 2.0
    dx = zeros(2)
    dynamics(OCP)(dx, 0.0, x, u, v)
    check("dynamics", dx[1] == 0.5 && dx[2] == 0.25)
    check("costs", mayer(OCP)(x, x, v) == 2 && lagrange(OCP)(0.0, x, u, v) == 0.125)
    path, boundary = path_constraints_nl(OCP), boundary_constraints_nl(OCP)
    c, b = zeros(dimension(path)), zeros(dimension(boundary))
    path.f!(c, 0.0, x, u, v)
    boundary.f!(b, x, x, v)
    check("path constraints", c[1] == 2.25)
    check("boundary constraints", b[end] == 4.25)
    return nothing
end

function change_numbers()
    ocp = with_bounds(OCP, :u_box; lb=-2, ub=2.5)
    check(
        "with_bounds",
        constraint_bounds(ocp, :u_box)[2][1] == 2.5 && typeof(ocp) === typeof(OCP),
    )
    moved = with_times(OCP; t0=-1)
    check("with_times", initial_time(moved) == -1)
    same = OptimalControlModels.map_functions(identity, OCP)
    check("map_functions", has_constraints(same, :path))
    return nothing
end

function read_solution()
    grid = [0.0, 1.0, 2.0]
    sol = Solution(
        OCP;
        state=(grid, [1.0 2.0 3.0; 0.0 0.5 1.0]),
        control=(grid, [0.0, 0.5, 3.0]),
        variable=2.0,
        costate=t -> [t, 1.0],
        multipliers=(path=(upper=(grid, [0.0, 0.5, 0.0]),),),
        objective=2.5,
        successful=true,
        iterations=12,
    )
    check("state", state(sol)(0.5)[1] == 1.5 && length(time_grid(sol)) == 3)
    check("control", control(sol)(1.0) == 0.5)
    check("costate", costate(sol)(0.5)[1] == 0.5)
    check("multipliers", multipliers(sol, :path).upper(1.0) == 0.5)
    check("report", objective(sol) == 2.5 && successful(sol) && iterations(sol) == 12)
    check("violation", computed_violation(sol) == 4.0)       # 3 + 3² ≤ 8
    # of one constraint, whose label is known at run time only
    largest = 0.0
    for label in constraint_labels(OCP)
        largest = max(largest, computed_violation(sol, label))
    end
    check("violation of a constraint", largest == 4.0)
    check("violation of a box", computed_violation(sol, :u_box) == 2.0)
    return nothing
end

# the errors: their type is found with `isa`, then their text can be read
function thrown(f::F) where {F}
    try
        f()
    catch e
        e isa IncorrectArgument && return "IncorrectArgument: " * e.msg
        e isa PreconditionError && return "PreconditionError: " * e.msg
        e isa InconsistentSolution && return sprint(showerror, e)
        e isa InconsistentModel && return sprint(showerror, e)
        return "another exception"
    end
    return "nothing"
end
function meet_errors()
    check("free time", startswith(thrown(() -> final_time(OCP)), "PreconditionError"))
    check(
        "unknown label",
        startswith(thrown(() -> with_bounds(OCP, :nope; ub=1)), "PreconditionError"),
    )
    wrong() = Solution(
        OCP;
        state=t -> 1.0,
        control=t -> 0.0,
        variable=2.0,
        objective=0.0,
        successful=false,
    )
    check("wrong solution", startswith(thrown(wrong), "InconsistentSolution"))
    sol = Solution(
        OCP;
        state=t -> [1.0 + t, 0.0],
        control=t -> 0.0,
        variable=2.0,
        objective=0.0,
        successful=false,
    )
    check("no grid", startswith(thrown(() -> computed_violation(sol)), "PreconditionError"))
    check("violation without a grid", computed_violation(sol, :start) == 0.0)
    check(
        "no such constraint",
        startswith(thrown(() -> computed_violation(sol, :nope)), "PreconditionError"),
    )
    check(
        "time point at the initial time",
        startswith(thrown(() -> with_times(QU; t0=0.5)), "InconsistentModel"),
    )
    return nothing
end

# ---------------------------------------------------------------------------------------
# A quantum problem: one spin
# ---------------------------------------------------------------------------------------

const SX, SY, SZ = spin_matrices(2)
const QU = let pre = PreModel()
    time!(pre; t0=0.0, tf=1.0)
    time_point!(pre, "half"; t=0.5)
    quantum_state!(pre, [2], :propagator, "U")
    control!(pre, 1)
    initial_state!(pre, I)
    hamiltonian_term!(pre, 1, SZ, 2.0)
    hamiltonian_term!(pre, 1, SX, (t, u, v) -> u; uses=:control, label=:drive)
    constraint!(pre, :input; f=(c, t, u, v) -> (c[1]=u^2; nothing), ub=4, label=:power)
    constraint!(pre, :point; equals=ComplexF64[0 1; 1 0], label=:gate)
    constraint!(pre, :point; f=Expectation([1 0; 0 0]), time="half", ub=1, label=:middle)
    objective!(pre, :min; input=(t, u, v) -> u^2)
    time_dependence!(pre; autonomous=true)
    build(pre)
end
propagator(t) = cos(t) * Matrix{ComplexF64}(I, 2, 2)

function read_quantum()
    H = hamiltonian_matrix(QU, 0.0, 3.0, nothing)
    check("Hamiltonian", H[1, 1] == 2 * SZ[1, 1] && H[1, 2] == 3 * SX[1, 2])
    q = propagator(0.0)
    dq = similar(q)
    dynamics(QU)(dq, 0.0, q, 3.0, nothing)
    check("quantum dynamics", dq[1, 2] == -im * H[1, 2])
    block = constraint_block(QU, :point)
    d = zeros(dimension(block))
    block_function(block, :gate)(d, q, nothing)
    check("constraint at a time point", any(!iszero, d))
    qu = with_times(with_bounds(QU, :power; ub=9); tf=2)
    check("edits of a quantum model", final_time(qu) == 2)
    sol = Solution(QU; state=propagator, control=t -> 3t, objective=1.0, successful=true)
    check("quantum violation", computed_violation(sol; grid=[0.0, 1.0]) == 5.0)
    check("violation at a time point", computed_violation(sol, :gate) == 1.0)
    check("violation at an interior time", computed_violation(sol, :middle) == 0.0)
    check("quantum solution", state(sol)(1.0)[1, 1] == cos(1.0) && control(sol)(1.0) == 3)
    return nothing
end

function @main(args::Vector{String})::Cint
    read_model()
    call_functions()
    change_numbers()
    read_solution()
    meet_errors()
    read_quantum()
    return FAILED[] == 0 ? 0 : 1
end
