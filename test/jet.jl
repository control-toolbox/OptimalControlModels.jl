# Static analysis with JET, run by CI on the current Julia release (not part of runtests.jl,
# since JET versions are tied to Julia minor versions):
#   julia -e 'using Pkg; Pkg.activate(temp=true); Pkg.develop(path=pwd()); Pkg.add("JET"); include("test/jet.jl")'
using JET
using OptimalControlModels
JET.test_package(OptimalControlModels; target_modules=(OptimalControlModels,))
