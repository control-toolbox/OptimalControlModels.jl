# Runs the test files of CTModels that describe problems, unmodified (only
# their `using` lines are redirected to layer.jl), and records the result
# of every assertion: julia record.jl <CTModels clone>/test/suite <out> [ocm]. See README.md.
using Test, Logging
const SUITE, OUT = ARGS[1], ARGS[2]
const ON_OCM = length(ARGS) > 2
module TestData
const VERBOSE = false
const SHOWTIMING = false
end
const LOG = Tuple{String,String,Int,String,String}[]     # file, set, line, result, detail
const FILE = Ref("")
struct Rec <: Test.AbstractTestSet
    description::String
end
Rec(d::AbstractString; kw...) = Rec(String(d))
# the line in the test file, 0 for an assertion made by a macro of Test (@test_nowarn)
function line(r)
    s = r.source
    return isnothing(s) || !endswith(string(s.file), FILE[]) ? 0 : s.line
end
function Test.record(ts::Rec, r::Test.Broken)
    return (push!(LOG, (FILE[], ts.description, 0, "broken", "")); r)
end
function Test.record(ts::Rec, r::Test.LogTestFailure)
    push!(
        LOG,
        (
            FILE[],
            ts.description,
            line(r),
            "fail",
            "LOG " * replace(
                first(
                    string(
                        r.orig_expr, " | ", r.patterns, " | ", [l.message for l in r.logs]
                    ),
                    400,
                ),
                '\n' => ' ',
            ),
        ),
    )
    return r
end
function Test.record(ts::Rec, r::Test.Result)
    kind = if r isa Test.Pass
        "pass"
    elseif r isa Test.Fail
        "fail"
    else
        (r.test_type === :nontest_error ? "abort" : "error")
    end
    detail = if r isa Test.Pass
        ""
    elseif r isa Test.Fail
        string(
            "THROWN=",
            if r.test_type === :test_throws_wrong || r.test_type === :test_throws_nothing
                first(string(r.test_type, " ", r.value), 160)
            else
                ""
            end,
            "; ",
            r.orig_expr,
            " | ",
            something(r.data, ""),
        )
    else
        string(r.orig_expr, " | ", first(r.value, 300))
    end
    push!(
        LOG,
        (
            FILE[],
            ts.description,
            line(r),
            kind,
            replace(first(detail, 400), '\n' => ' ', '\t' => ' '),
        ),
    )
    return r
end
Test.record(ts::Rec, ::Rec) = nothing
Test.finish(ts::Rec) = ts
if ON_OCM
    include("layer.jl")
end
for d in ("building", "components", "models", "integration", "display"),
    f in readdir(joinpath(SUITE, d))

    f in ("test_hamiltonians.jl", "test_build_examodel.jl") && continue   # legacy.md, §6
    endswith(f, ".jl") || continue
    FILE[] = joinpath(d, f)
    src = read(joinpath(SUITE, d, f), String)
    if ON_OCM
        src = replace(
            src, r"^using (CTModels|CTBase|Plots|JLD2|JSON)\b"m => s"using Main.\1"
        )
    end
    try
        include_string(Main, src, joinpath(SUITE, d, f))
        fn = Symbol(splitext(f)[1])
        @testset Rec "file" begin
            Base.invokelatest(getfield(Main, fn))
        end
    catch e
        push!(
            LOG,
            (FILE[], "", 0, "load", replace(first(sprint(showerror, e), 300), '\n' => ' ')),
        )
    end
end
open(OUT, "w") do io
    return foreach(r -> println(io, join(r, '\t')), LOG)
end
c(k) = count(r -> r[4] == k, LOG)
println(
    "pass ",
    c("pass"),
    "  fail ",
    c("fail"),
    "  error ",
    c("error"),
    "  abort ",
    c("abort"),
    "  load ",
    c("load"),
)
