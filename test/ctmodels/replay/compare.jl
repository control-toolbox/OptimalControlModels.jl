# Compares two records made by record.jl, and gives the reason of every assertion that passes
# with CTModels and not with OCM: julia compare.jl <record of CTModels> <record of OCM>.
# An assertion without a reason is an error.

const REASONS = [
    :outside => "solutions, initial guesses, serialisation, plots, solving",
    :internal => "internal types, fields and functions of CTModels",
    :text => "text of messages, warnings and display",
    :order => "order of the setters, free in OCM",
    :exception => "type of the exception",
    :definition => "no definition is `nothing`; the expression is copied",
    :labels => "labels given by default: readable instead of `gensym`",
    :incomplete => "type that does not implement the interface",
    :time_names => "names of the time points: t0, tf",
    :absent => "absent control or variable: `nothing`",
    :infinite => "bounds that are all infinite: rejected",
    :premodel => "a pre-model is not a model",
]

# (file, lines) => reason; the first match holds. Line 0 is for the assertions
# made by the macros @test_warn and @test_nowarn.
const RULES = [
    ("building/test_building_exceptions.jl", [76, 126, 165]) => :order,
    ("building/test_building_exceptions.jl", 1:999) => :text,
    ("building/test_constraints.jl", [72, 79, 86, 96]) => :exception,
    ("building/test_constraints.jl", [324, 347, 374, 0]) => :text,
    ("building/test_constraints.jl", 450:532) => :internal,
    ("building/test_control_zero.jl", [28]) => :absent,
    ("building/test_control_zero.jl", [172, 459]) => :text,
    ("building/test_control_zero.jl", 179:571) => :outside,
    ("building/test_dedup.jl", [59, 113]) => :text,
    ("building/test_dedup.jl", [78]) => :exception,
    ("building/test_dedup.jl", [134]) => :internal,
    ("building/test_defaults.jl", [17]) => :internal,
    ("building/test_defaults.jl", 22:26) => :labels,
    ("building/test_defaults.jl", [18, 47, 65, 66]) => :outside,
    ("building/test_definition.jl", 1:999) => :definition,
    ("building/test_dynamics.jl", [176, 185]) => :exception,
    ("building/test_dynamics.jl", [209, 219, 250, 269, 279]) => :order,
    ("building/test_dynamics.jl", 323:348) => :internal,
    ("building/test_name_conflicts_integration.jl", [0]) => :infinite,
    ("building/test_objective.jl", [94, 111, 132]) => :order,
    ("building/test_times.jl", [183, 186]) => :incomplete,
    ("components/test_components.jl", [46, 47]) => :definition,
    ("components/test_components.jl", [86, 87]) => :time_names,
    ("components/test_components.jl", 51:145) => :outside,
    ("components/test_contracts.jl", [86]) => :outside,
    ("components/test_contracts.jl", [103, 123]) => :absent,
    ("components/test_contracts.jl", 137:139) => :definition,
    ("components/test_contracts.jl", 160:211) => :incomplete,
    ("components/test_model_types.jl", [21]) => :premodel,
    ("components/test_model_types.jl", [52]) => :internal,
    ("display/test_inspection_callables.jl", 69:87) => :text,
    ("display/test_print.jl", [39, 40, 48, 49]) => :internal,
    ("display/test_print.jl", 1:999) => :text,
    ("display/test_type_show.jl", 1:999) => :outside,
    ("integration/test_ocp.jl", [141, 142, 267, 268, 295, 296, 323, 324]) => :time_names,
    ("models/test_constraint_rows.jl", [73]) => :exception,
    ("models/test_model.jl", [28, 34, 40, 49, 56, 64, 79, 472]) => :exception,
    ("models/test_model.jl", [129]) => :text,
    ("models/test_model.jl", [453]) => :outside,
    ("models/test_model.jl", 534:625) => :internal,
    ("models/test_unnamed_labels.jl", [104:118; 168]) => :labels,
    ("models/test_unnamed_labels.jl", 128:146) => :internal,
    ("models/test_unnamed_labels.jl", 89:239) => :outside,
    ("models/test_variable_control_checks.jl", [85, 108]) => :internal,
]

function passes(path)
    count = Dict{Tuple{String,Int},Int}()
    for l in eachline(path)
        file, _, line, result = split(l, '\t')
        key = (String(file), parse(Int, line))
        result == "pass" && (count[key] = get(count, key, 0) + 1)
    end
    return count
end

function reason(file, line)
    for ((f, lines), r) in RULES
        f == file && line in lines && return r
    end
    return error("no reason for $file:$line")
end

# the reference must be complete: a file that does not load would leave the count
for l in eachline(ARGS[1])
    split(l, '\t')[4] == "pass" || error("not passed with CTModels itself: $l")
end
const CT, OCM = passes(ARGS[1]), passes(ARGS[2])
lost = Dict(r => 0 for (r, _) in REASONS)
files = Dict{String,Vector{Int}}()     # assertions, passed
for ((file, line), n) in CT
    ok = min(n, get(OCM, (file, line), 0))
    files[file] = get(files, file, [0, 0]) + [n, ok]
    ok == n || (lost[reason(file, line)] += n - ok)
end
total, passed = sum(values(files))
for f in sort!(collect(keys(files)))
    println(rpad(f, 48), lpad(files[f][2], 5), " / ", files[f][1])
end
println("\nassertions ", total, ", passed ", passed, ", not passed ", total - passed)
for (r, text) in REASONS
    println(lpad(lost[r], 5), "  ", text)
end
