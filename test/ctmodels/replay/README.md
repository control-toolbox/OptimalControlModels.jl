**Replay of the tests of CTModels**

These scripts run the test files of CTModels.jl v0.21.4 that describe problems, unmodified, on OCM, and count the assertions that pass. The counts are in `legacy.md`, §1. They are run by hand, not by the test suite: they need a clone of CTModels, and a Julia environment `ENV` with CTModels v0.21.4, CTBase, Plots, JLD2 and JSON.

```bash
git clone --branch v0.21.4 https://github.com/control-toolbox/CTModels.jl CT
julia --project=ENV test/ctmodels/replay/record.jl CT/test/suite ct.tsv
julia --project=.   test/ctmodels/replay/record.jl CT/test/suite ocm.tsv ocm
julia test/ctmodels/replay/compare.jl ct.tsv ocm.tsv
```

1. `record.jl` records the result of each assertion.
2. `layer.jl` gives to OCM the names, the orders of arguments and the forms of results of CTModels, as `legacy.md` says. It adds no check to OCM. It is a test tool, not a compatibility package.
3. `compare.jl` gives the reason of each assertion that does not pass; an assertion without a reason is an error. When an error stops a set of tests, the assertions not reached count as not passed.
