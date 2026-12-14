# A minimal domain submodule, written outside the package with its public API and its
# domain interface only (OptimalControlModels.DOMAIN_INTERFACE): problems whose state is a
# real square matrix X ∈ R^{n×n}. It is the starting point of the developer guide, chapter
# "Adding a domain submodule": copy it to start a domain, in `src/<Domain>/` of a fork.
#
# The dynamics and the costs see the matrix as the vector vec(X), of length n², so that the
# functional API of the package applies as it is.
module MatrixDomain

using OptimalControlModels
using OptimalControlModels: AbstractModel, AbstractArgument
using OptimalControlModels: Basics, Arguments, Dynamics, Models, PreModels, Display
# internal modules, used through the domain interface only: their names are qualified
using OptimalControlModels: Syntax, Abstract, Resolution

export MatrixState, MatrixModel, matrix_state!, matrix_order, matrix_problem

# ---------------------------------------------------------------------------------------
# 1. The state: an argument of the problem
# ---------------------------------------------------------------------------------------

"A state that is a real `n × n` matrix, named `name`."
struct MatrixState <: AbstractArgument
    name::String
    n::Int
end
Basics.dimension(a::MatrixState) = a.n^2
Basics.components(::MatrixState) = String[]      # its entries have no names
Arguments.argument_names(a::MatrixState) = [a.name]
Arguments.is_time_dependent(::MatrixState) = true

"Declare the state of `pre` as a real `n × n` matrix."
function matrix_state!(pre::PreModel, n, name="X"; replace::Bool=false)
    setter = "matrix_state!"
    PreModels.check_once(pre, :state, replace, setter)
    (n isa Integer && !(n isa Bool) && n ≥ 1) || throw(
        IncorrectArgument(
            "the order of the matrix must be a positive integer";
            got=repr(n),
            expected="an integer at least 1",
            suggestion="give the number of rows of the square matrix",
            context=setter,
        ),
    )
    nm = string(name)
    PreModels.check_name(nm, "state", setter)
    a = MatrixState(nm, n)
    PreModels.check_new_names(pre, Arguments.argument_names(a), :state, setter)
    pre.state = a
    return nothing
end

# ---------------------------------------------------------------------------------------
# 2. The model type, made by `build` when the state is a `MatrixState`
# ---------------------------------------------------------------------------------------

"A problem whose state is a real square matrix: the fields of a `Model`, typed."
struct MatrixModel{TD,CD,VD,PD,TI,C,V,EX,DY,D,O,CS,DEF} <: AbstractModel
    time::Arguments.TimeArgument
    times::TI
    state::MatrixState
    control::C
    variable::V
    extensions::EX
    dynamics_declaration::DY
    dynamics::D
    objective::O
    constraints::CS
    constraint_declarations::AbstractDict{Symbol,Any}
    default_labels::Set{Symbol}
    declared_time_dependence::Union{Nothing,Type{<:TimeDependence}}
    definition::DEF
end

function Models.freeze(state::MatrixState, pre, (TD, CD, VD, PD), ext, blocks, def)
    decl = copy(pre.dynamics)
    dyn = Dynamics.assemble_dynamics(decl, Basics.dimension(state))
    types = typeof.((pre.times, pre.control, pre.variable, ext, decl, dyn))
    O, CS, DEF = typeof(pre.objective), typeof(blocks), typeof(def)
    return MatrixModel{TD,CD,VD,PD,types...,O,CS,DEF}(
        pre.time,
        pre.times,
        state,
        pre.control,
        pre.variable,
        ext,
        decl,
        dyn,
        pre.objective,
        blocks,
        PreModels.copy_declarations(pre.constraints),
        copy(pre.default_labels),
        pre.time_dependence,
        def,
    )
end
# the pieces of the dynamics, read by the test kit
function Dynamics.dynamics_parts(ocp::MatrixModel)
    return Dynamics.dynamics_parts(ocp.dynamics_declaration, Basics.dimension(ocp.state))
end
Models.own_parts(::MatrixModel) = (;)                # nothing besides the fields of a Model
Models.time_dependence(::MatrixModel{TD}) where {TD} = TD
Models.control_dependence(::MatrixModel{TD,CD}) where {TD,CD} = CD
Models.variable_dependence(::MatrixModel{TD,CD,VD}) where {TD,CD,VD} = VD
Models.parameter_dependence(::MatrixModel{TD,CD,VD,PD}) where {TD,CD,VD,PD} = PD

"The order `n` of the matrix state."
matrix_order(ocp::MatrixModel) = ocp.state.n

# ---------------------------------------------------------------------------------------
# 3. A statement of `@def`: `X ∈ Mat^n, state`
# ---------------------------------------------------------------------------------------

function Syntax.read_space(::Val{:Mat}, r, name, membership, role, replace; given::Bool)
    set = membership.args[3]
    role === :state ||
        Syntax.fail_syntax("`$name` is in a set of matrices, and is not the state")
    (Syntax.is_call(set, :^) && length(set.args) == 3) || Syntax.fail_syntax(
        "the set is not understood"; suggestion="write `$name ∈ Mat^n, state`"
    )
    given && Syntax.fail_syntax("a matrix state has no component names")
    return Syntax.Draft(
        :matrix_state;
        name,
        components=Symbol[],
        parts=Any[Syntax.capture_expr(r, set.args[3])],
        replace,
    )
end

function Abstract.apply_statement!(::Val{:matrix_state}, pre::PreModel, s, tab)
    n = Resolution.constant(
        Resolution.resolve(tab, only(s.parts)), "the order of the matrix"
    )
    matrix_state!(pre, n, s.name; replace=s.replace)
    return Abstract.Declared((:state,))
end

# ---------------------------------------------------------------------------------------
# 4. The display
# ---------------------------------------------------------------------------------------

Display.title(::MatrixModel) = "Matrix optimal control problem"
function Display.state_lines(a::MatrixState, p, nm::Display.DisplayNames)
    return ["matrix" => "$(a.name) ∈ R^($(a.n)×$(a.n)), seen as vec($(a.name))"]
end

# ---------------------------------------------------------------------------------------
# 5. A test problem: Ẋ = u X on [0, 1], X(0) = I, minimise ∫ u², with X(1) = 2I
# ---------------------------------------------------------------------------------------

"A test problem of the domain, with a matrix state of order `n`."
function matrix_problem(n::Int=2)
    pre = PreModel()
    time!(pre; t0=0, tf=1)
    @update! pre begin
        X ∈ Mat^($n), state
    end
    control!(pre, 1)
    dynamics!(pre, (dx, t, x, u, v) -> (dx.=u .* x; nothing))
    objective!(pre, :min; lagrange=(t, x, u, v) -> u^2)
    time_dependence!(pre; autonomous=true)
    In = vec(I_n(n))
    constraint!(
        pre,
        :boundary;
        f=(r, x0, xf, v) -> (r.=[x0 .- In; xf .- 2 .* In]; nothing),
        lb=zeros(2n^2),
        ub=zeros(2n^2),
        label=:ends,
    )
    return build(pre)
end
I_n(n) = [i == j ? 1.0 : 0.0 for i in 1:n, j in 1:n]

end # module
