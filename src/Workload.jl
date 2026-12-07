"""
Code run when the package is precompiled, so that the first block of a session does not wait
for what depends on no block: each kind of statement, the display, an update, and a block
with an error.
"""
module Workload

using PrecompileTools: @compile_workload, @setup_workload
using ..Abstract: @def, @update
using ..Definitions: expression

@setup_workload begin
    a = 2.0
    @compile_workload begin
        ocp = @def begin
            v = (tf, λ) ∈ R², variable
            t ∈ [0, tf], time
            x = (q, p) ∈ R², state
            u ∈ R, control
            s = q + p
            x(0) == [1, 0], start
            q(tf)^2 + p(0) == 0, finish
            s(tf) ≤ 3
            tf ≥ 0.1
            -1 ≤ u(t) ≤ 1
            x[1:2](t) ≤ [a, 5]
            q(t)^2 + u(t)^2 ≤ 4, path
            ẋ(t) == [p(t), u(t) - $a * λ * t]
            tf + 0.5∫(u(t)^2) → min
        end
        show(IOContext(devnull, :limit => true), MIME("text/plain"), ocp)
        expression(ocp)
        new = @update ocp begin
            q(t)^2 + u(t) ≤ 5, path, replace
            finish, remove
        end
        new == ocp
        # fixed times, pieces of dynamics, a scalar control and no variable
        @def begin
            t ∈ [0, 1], time
            x ∈ R^2, state
            u ∈ R, control
            ∂(x₁)(t) == x₂(t)
            ∂(x[2])(t) == u(t)
            x(0) == [0, 0]
            x₁(1) → max
        end
        try
            @def begin
                t ∈ [0, 1], time
                x ∈ R, state
                u ∈ R, control
                u(0) ≤ 1
            end
        catch e
            showerror(devnull, e)
        end
    end
end

end # module
