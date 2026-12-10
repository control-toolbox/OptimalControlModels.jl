# Getting started

## Installation

The package is not registered yet:

```julia
using Pkg
Pkg.add(url="https://github.com/control-toolbox/OptimalControlModels.jl")
```

## A first model

The energy-optimal double integrator: minimise ``\frac{1}{2}\int_0^1 u(t)^2\,\mathrm{d}t``
subject to ``x_1' = x_2``, ``x_2' = u``, ``x(0) = (-1, 0)`` and ``x(1) = (0, 0)``.

```@example first
using OptimalControlModels

pre = PreModel()
time!(pre; t0=0, tf=1)
state!(pre, 2, "x", ["q", "v"])
control!(pre, 1)
dynamics!(pre, (dx, t, x, u, v) -> (dx[1] = x[2]; dx[2] = u; nothing))
objective!(pre, :min; lagrange=(t, x, u, v) -> u^2 / 2)
constraint!(
    pre, :boundary;
    f=(r, x0, xf, v) -> (r[1:2] .= x0; r[3:4] .= xf; nothing),
    lb=[-1, 0, 0, 0], ub=[-1, 0, 0, 0], label=:endpoints,
)
time_dependence!(pre; autonomous=true)
ocp = build(pre)
```

The model is immutable; read it with the getters:

```@example first
state_dimension(ocp), control_dimension(ocp),
criterion(ocp), has_lagrange_cost(ocp)
```

```@example first
dx = zeros(2)
dynamics(ocp)(dx, 0.0, [1.0, 2.0], 3.0, nothing)
dx
```

The control has dimension 1, so the callbacks receive it as a scalar; the problem has no
variable, so they receive `v = nothing`. See the [specification](spec.md) for every
convention.

## The same model, as on paper

The macro `@def` takes the mathematical statements, and gives a model of the same type,
read with the same getters:

```@example first
ocp = @def begin
    t ∈ [0, 1], time
    x = (q, v) ∈ R², state
    u ∈ R, control
    x(0) == [-1, 0]
    x(1) == [0, 0]
    ẋ(t) == [v(t), u(t)]
    0.5∫(u(t)^2) → min
end
```

Here `v` is the name of a component of the state. See [Abstract syntax](abstract.md).
