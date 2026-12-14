# Build the documentation (makedocs, then the VitePress build into docs/build/1):
#   julia --project=docs docs/make.jl
# Preview the built site at http://localhost:4173/ (no system Node needed):
#   julia --project=docs -e 'using DocumenterVitepress; DocumenterVitepress.run_vitepress_command("docs/build", "preview")'
# Live reload while editing pages, at http://localhost:5173/ (rerun makedocs for docstrings):
#   julia --project=docs -e 'using DocumenterVitepress; DocumenterVitepress.dev_docs("docs/build")'
# On a cluster node, tunnel the port from the laptop:
#   ssh -J <login-node> -L 4173:localhost:4173 <node>
push!(LOAD_PATH, joinpath(@__DIR__, ".."))

using Documenter
using DocumenterVitepress
using OptimalControlModels

DocMeta.setdocmeta!(
    OptimalControlModels, :DocTestSetup, :(using OptimalControlModels); recursive=true
)

repo_url = "github.com/control-toolbox/OptimalControlModels.jl"

# API reference: one section per submodule, generated so that a new submodule is covered
# without editing the page (docs/src/api.md is git-ignored).
const OCM = OptimalControlModels
function submodules_of(M)
    out = Module[]
    for s in names(M; all=true)
        isdefined(M, s) || continue
        m = getfield(M, s)
        (m isa Module && m !== M && parentmodule(m) === M) || continue
        append!(out, (m, submodules_of(m)...))
    end
    return out
end
submodules = submodules_of(OCM)
open(joinpath(@__DIR__, "src", "api.md"), "w") do io
    println(io, "# API reference\n")
    println(
        io, "```@docs\nOptimalControlModels\nOptimalControlModels.DOMAIN_INTERFACE\n```\n"
    )
    for m in submodules
        path = join(fullname(m)[2:end], ".")
        println(io, "## ", path, "\n")
        println(io, "```@autodocs\nModules = [OptimalControlModels.", path, "]\n```\n")
    end
end

# Where the site is deployed, decided once, so that DocumenterVitepress builds for the
# base that `deploydocs` will use. A pull request deploys a preview only when
# DOCUMENTER_PUSH_PREVIEW is set to "true".
push_preview = get(ENV, "DOCUMENTER_PUSH_PREVIEW", "false") == "true"
deploy_decision = Documenter.deploy_folder(
    Documenter.auto_detect_deploy_system();
    repo=repo_url,
    devbranch="main",
    devurl="dev",
    push_preview=push_preview,
)

# `draft = true` skips the execution of `@example` and `@repl` blocks, for a fast local
# check of navigation, links and rendering. The committed value is `false`.
draft = false

# The domain interface, as a table: module, hooks, helpers.
function domain_table()
    (; hooks, helpers) = OptimalControlModels.DOMAIN_INTERFACE
    mods = sort!(unique([first(split(x, '.')) for x in (hooks..., helpers...)]))
    cell(xs, m) =
        join(["`$(split(x, '.'; limit=2)[2])`" for x in xs if startswith(x, m * ".")], ", ")
    rows = ["| `$m` | $(cell(hooks, m)) | $(cell(helpers, m)) |" for m in mods]
    return join(["| Module | Hooks | Helpers |", "| :--- | :--- | :--- |", rows...], "\n")
end

# Developer guide: the code of the interior-point example is the file used by the tests
# (test/extensions/), inserted into the page so that page and tests cannot diverge.
let template = read(joinpath(@__DIR__, "src-templates", "developer.md"), String)
    code = read(
        joinpath(@__DIR__, "..", "test", "extensions", "InteriorPointConstraints.jl"),
        String,
    )
    domain = read(joinpath(@__DIR__, "..", "test", "domains", "MatrixDomain.jl"), String)
    write(
        joinpath(@__DIR__, "src", "developer.md"),
        replace(
            template,
            "<!-- INTERIOR_POINT_CODE -->" => rstrip(code),
            "<!-- MATRIX_DOMAIN_CODE -->" => rstrip(domain),
            "<!-- DOMAIN_INTERFACE_TABLE -->" => domain_table(),
        ),
    )
end

makedocs(;
    draft=draft,
    remotes=nothing,
    sitename="OptimalControlModels.jl",
    modules=[OptimalControlModels; submodules],
    format=DocumenterVitepress.MarkdownVitepress(;
        repo=repo_url,
        devbranch="main",
        devurl="dev",
        sidebar_drawer=true,
        deploy_decision=deploy_decision,
    ),
    pages=[
        # index.md is the VitePress root, not listed here
        "Getting started" => "getting-started.md",
        "Tutorial" => "tutorial.md",
        "Editing models" => "editing.md",
        "Reading a model" => "reading.md",
        "Solutions" => "solutions.md",
        "Compiled programs" => "compiled.md",
        "Specification" => "spec.md",
        "Abstract syntax" => "abstract.md",
        "Quantum models" => "quantum.md",
        "Tutorial on quantum models" => "quantum-tutorial.md",
        "Developer guide" => "developer.md",
        "API reference" => "api.md",
        "About" => ["Logo" => "logo.md"],
    ],
)

DocumenterVitepress.deploydocs(;
    repo=repo_url,
    target=joinpath(@__DIR__, "build"),
    branch="gh-pages",
    devbranch="main",
    push_preview=push_preview,
)
