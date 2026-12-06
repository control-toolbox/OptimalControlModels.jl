# Build the documentation:
#   julia --project=docs docs/make.jl
# Serve the built site:
#   npx serve docs/build/1 --listen 5173
push!(LOAD_PATH, joinpath(@__DIR__, ".."))

using Documenter
using DocumenterVitepress
using OptimalControlModels

DocMeta.setdocmeta!(
    OptimalControlModels, :DocTestSetup, :(using OptimalControlModels); recursive=true
)

repo_url = "github.com/control-toolbox/OptimalControlModels.jl"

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

makedocs(;
    draft=draft,
    remotes=nothing,
    sitename="OptimalControlModels.jl",
    modules=[OptimalControlModels],
    format=DocumenterVitepress.MarkdownVitepress(;
        repo=repo_url,
        devbranch="main",
        devurl="dev",
        sidebar_drawer=true,
        deploy_decision=deploy_decision,
    ),
    pages=[
        # index.md is the VitePress root, not listed here
        "Specification" => "spec.md",
        "API reference" => "api.md",
    ],
)

DocumenterVitepress.deploydocs(;
    repo=repo_url,
    target=joinpath(@__DIR__, "build"),
    branch="gh-pages",
    devbranch="main",
    push_preview=push_preview,
)
