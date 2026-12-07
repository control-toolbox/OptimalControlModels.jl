**Checks of the abstract syntax against other packages**

`coverage.jl` is part of the test suite. The two other scripts are run by hand, from the root of the repository; neither package is a dependency. The results are in `legacy.md`, §9.

1. `replay.jl` runs test files of [CTParser.jl](https://github.com/control-toolbox/CTParser.jl) (v0.9.7, b62e7b6) on the `@def` of OCM. A statement that throws is printed, and the next ones still run.

   ```
   julia --project=. test/ctparser/replay.jl <CTParser.jl>/test/test_onepass_fun.jl
   ```

2. `collection.jl` parses the problems of [OptimalControlProblems.jl](https://github.com/control-toolbox/OptimalControlProblems.jl) (9308d16), evaluates their functions at a random point, and compares the two versions of a problem (vectors and scalars) when there are two.

   ```
   julia --project=. test/ctparser/collection.jl <OptimalControlProblems.jl>
   ```

Of `test_control_zero.jl`, only the sets before the first one on `Init` were run, in a copy without the line `include(…"utils.jl")`, and with `CTBase` instead of `Exceptions`.
