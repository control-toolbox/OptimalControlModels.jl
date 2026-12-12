# The core names used by the domain submodules, for the guard of test_meta.jl.

# The code of a Julia file, without its comments and docstrings (approximately: a `#`
# after an even number of `"` on its line starts a comment).
function code_text(s)
    s = replace(s, r"\"\"\".*?\"\"\""s => "\"\"", r"#=.*?=#"s => "")
    lines = map(split(s, '\n')) do l
        for i in findall('#', l)
            iseven(count(==('"'), l[1:prevind(l, i)])) && return l[1:prevind(l, i)]
        end
        return l
    end
    return join(lines, '\n')
end

# The submodules of the core that are in a folder of their own (MOD1): not domains.
const CORE_FOLDERS = ("Solutions", "Trajectories")

# The folders of the domains: every other folder `src/<Domain>/` of the package, and
# `test/domains/` for the domains written outside it.
function domain_dirs(root)
    src = joinpath(root, "src")
    dirs = [
        joinpath(src, d) for
        d in readdir(src) if isdir(joinpath(src, d)) && !(d in CORE_FOLDERS)
    ]
    isdir(joinpath(root, "test", "domains")) &&
        push!(dirs, joinpath(root, "test", "domains"))
    return dirs
end
function domain_files(root)
    return [
        joinpath(path, n) for dir in domain_dirs(root) for (path, _, names) in walkdir(dir)
        for n in names if endswith(n, ".jl")
    ]
end

function core_modules(root)
    return filter!(
        !=("OptimalControlModels"),
        sort!(
            [
                [
                    splitext(f)[1] for
                    f in readdir(joinpath(root, "src")) if endswith(f, ".jl")
                ]
                collect(CORE_FOLDERS)
            ],
        ),
    )
end

# The core names used by the domains, read from their lines `using ..M: …` (or
# `using OptimalControlModels.M: …`) and from their qualified uses `M.x`, as
# "M.x" => files. What a bare `using` of an internal module brings is not seen: such
# lines are refused by `hidden_imports`.
function domain_uses(root)
    core = core_modules(root)
    qualified = Regex("\\b(" * join(core, "|") * ")\\.(@?\\w+!?)")
    imported = r"using\s+(?:\.\.|OptimalControlModels\.)(\w+)\s*:\s*((?:[^\n]*,\s*\n)*[^\n]*)"
    found = Dict{String,Vector{String}}()
    add!(m, x, file) = push!(get!(found, "$m.$x", String[]), relpath(file, root))
    for file in domain_files(root)
        s = code_text(read(file, String))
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

# The lines of the domains that bring names of an internal module of the core without
# listing them (a bare `using ..M`) or under another name (`as`, an assignment, `getfield`),
# as "file: line".
function hidden_imports(root)
    O = OptimalControlModels
    internal = filter(m -> !Base.ispublic(O, Symbol(m)), core_modules(root))
    out = String[]
    for file in domain_files(root), l in split(code_text(read(file, String)), '\n')
        any(m -> hides_module(l, m), internal) &&
            push!(out, "$(relpath(file, root)): $(strip(l))")
    end
    return out
end

# Whether the line `l` brings the module `m` without saying which of its names are used.
function hides_module(l, m)
    path = "(?:\\w+\\.)*$m\\b(?!\\s*[.(!])"        # the module itself, not `m.x`
    return any((
        "^\\s*using\\s+(\\.\\.|OptimalControlModels\\.)$m\\s*(,|\$)",
        "^\\s*using\\s+.*\\b$m\\b.*\\bas\\b",
        "(?<![=!<>])=\\s*\\(?\\s*(?:[\\w.]+\\s*,\\s*)*$path",      # `R = m`, `A, R = B, m`
        "\\b(?:getfield|getproperty|getglobal)\\(\\s*$path",
    )) do r
        return occursin(Regex(r), l)
    end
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
    # public in the package, as the same binding
    Base.ispublic(O, s) &&
        isdefined(O, s) &&
        getfield(O, s) === getfield(M, s) &&
        return false
    return !(Base.ispublic(O, Symbol(m)) && Base.ispublic(M, s))
end

function domain_interface()
    (; hooks, helpers) = OptimalControlModels.DOMAIN_INTERFACE
    return Set{String}([hooks..., helpers...])
end
