"""
Solutions of the quantum models: the arguments of the callbacks of their own shapes, taken
from a solution. The shape of the state and of the costate is that of `QuantumState`
(`Basics.value_size`).
"""
module QuantumSolutions

using ..QuantumConstraints
using ..Solutions: Solutions, arguments_along, arguments_at_ends

Solutions.arguments_along(::InputShape, t, q, u, v) = (t, u, v)
Solutions.arguments_at_ends(::StaticShape, d, q0, qf, v, at) = (v,)
Solutions.has_plain_arguments(::Union{InputShape,StaticShape}) = true
# the state at the time point of the constraint
Solutions.arguments_at_ends(::PointShape, d, q0, qf, v, at) = (at(d.time), v)
function Solutions.label_parts(b::PointBlock)
    return (b.functions, label -> (; time=b.times[label]))
end

end # module
