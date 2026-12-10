# The core names used by the domain submodules, for the guard of test_meta.jl.

# The core names used by the domain submodules: every folder `src/<Domain>/` of the
# package, and the domains written outside it in `test/domains/`. Read from their lines
# `using ..M: …` (or `using OptimalControlModels.M: …`) and from their qualified uses
# `M.x`, as "M.x" => files. A bare `using ..M` of an internal module is not seen: domain
# submodules list what they take from such a module (MOD4).
function domain_uses(root)
    src = joinpath(root, "src")
    core = sort!([splitext(f)[1] for f in readdir(src) if endswith(f, ".jl")])
    filter!(!=("OptimalControlModels"), core)
    dirs = [joinpath(src, d) for d in readdir(src) if isdir(joinpath(src, d))]
    isdir(joinpath(root, "test", "domains")) &&
        push!(dirs, joinpath(root, "test", "domains"))
    qualified = Regex("\\b(" * join(core, "|") * ")\\.(@?\\w+!?)")
    imported = r"using\s+(?:\.\.|OptimalControlModels\.)(\w+)\s*:\s*((?:[^\n]*,\s*\n)*[^\n]*)"
    found = Dict{String,Vector{String}}()
    add!(m, x, file) = push!(get!(found, "$m.$x", String[]), relpath(file, root))
    for dir in dirs, (path, _, names) in walkdir(dir), n in names
        endswith(n, ".jl") || continue
        file = joinpath(path, n)
        s = read(file, String)
        for u in eachmatch(imported, s)
            u[1] in core || continue
            for x in split(u[2], r"[,\s]+"; keepempty=false)
                x == u[1] || add!(u[1], x, file)
            end
        end
        for q in eachmatch(qualified, s)
            add!(q[1], q[2], file)
        end
    end
    return found
end

# Whether "M.x" is an internal name of the core: defined in the submodule `M`, not a module,
# and not public (public in the package, or public in a public submodule `M`).
function internal_name(mx)
    m, x = split(mx, '.'; limit=2)
    O = OptimalControlModels
    M = getfield(O, Symbol(m))
    s = Symbol(x)
    isdefined(M, s) || return false          # a word of a comment
    getfield(M, s) isa Module && return false
    Base.ispublic(O, s) && return false
    return !(Base.ispublic(O, Symbol(m)) && Base.ispublic(M, s))
end

function domain_interface()
    (; hooks, helpers) = OptimalControlModels.DOMAIN_INTERFACE
    return Set{String}([hooks..., helpers...])
end
