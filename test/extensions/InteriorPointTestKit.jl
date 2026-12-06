# The TestKit hooks of the interior-point extension (InteriorPointConstraints.jl), so that
# `TestKit.check_conventions` calls its callbacks. Kept in a file of their own so that the
# tests can check first that, without them, the kind is reported as not checked.
module InteriorPointTestKit

using OptimalControlModels
using OptimalControlModels.Constraints: EndpointShape
import OptimalControlModels.TestKit: block_callbacks, sample_arguments
using ..InteriorPointConstraints: InteriorShape, InteriorBlock

# one callback per label, each with its own rows, of shape (xτ, v)
function block_callbacks(b::InteriorBlock)
    return [
        ("interior constraint :$l", b.functions[l], length(b.rows[l]), InteriorShape()) for
        l in sort!(collect(keys(b.rows)); by=l -> first(b.rows[l]))
    ]
end

# a state, the variable and the extension arguments, sampled as for the endpoint shape
function sample_arguments(::InteriorShape, ocp::Model)
    x0, xf, v, e... = sample_arguments(EndpointShape(), ocp)
    return (xf, v, e...)
end

end # module
