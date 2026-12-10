# Guards on the sources themselves.

# The Julia and Markdown files of the package, its tests and its documentation, built
# or downloaded files left out.
function source_files(root)
    files = String[]
    for dir in ("src", "test", "docs")
        isdir(joinpath(root, dir)) || continue
        for (path, dirs, names) in walkdir(joinpath(root, dir))
            filter!(d -> !(d in ("build", "node_modules", ".vitepress")), dirs)
            for n in names
                (endswith(n, ".jl") || endswith(n, ".md")) &&
                    push!(files, joinpath(path, n))
            end
        end
    end
    return files
end

# The lines of Julia code of a file, as (number, text): every line of a .jl file, and the
# lines of the julia and @example/@repl/@setup blocks of a .md file.
function code_lines(file)
    lines = collect(enumerate(eachline(file)))
    endswith(file, ".jl") && return lines
    code, inside = similar(lines, 0), false
    for (i, l) in lines
        if startswith(lstrip(l), "```")
            fence = strip(lstrip(l)[4:end])
            inside = !inside && (startswith(fence, "julia") || startswith(fence, "@"))
        elseif inside
            push!(code, (i, l))
        end
    end
    return code
end

# Each line of Julia code of `files` that matches `pattern`, as "path:line: text".
function matching_lines(files, pattern, root)
    found = String[]
    for f in files, (i, l) in code_lines(f)
        occursin(pattern, l) && push!(found, "$(relpath(f, root)):$i: $(strip(l))")
    end
    return found
end

# `import` as a statement: at the start of a line, or after `;`, `begin`, `quote`, `@eval`.
const IMPORT = r"(^|;|\bbegin\b|\bquote\b|@eval)\s*import\s"

@testset "no import (MOD3)" begin
    root = pkgdir(OptimalControlModels)
    found = matching_lines(source_files(root), IMPORT, root)
    isempty(found) || @error "`import` found; write `using X: X` and extend `X.f`" found
    @test isempty(found)
    # the guard itself
    @test occursin(IMPORT, "    import X: f")
    @test occursin(IMPORT, "@eval" * " import X")
    @test occursin(IMPORT, "x = 1;" * " import Y")
    @test !occursin(IMPORT, "# the import layer")
end

# The core names used by the domain submodules: every folder `src/<Domain>/` of the
# package, and the domains written outside it in `test/domains/`. Read from their lines
# `using ..M: …` (or `using OptimalControlModels.M: …`) and from their qualified uses
# `M.x`, as "M.x" => files.
function domain_uses(root)
    src = joinpath(root, "src")
    core = sort!([splitext(f)[1] for f in readdir(src) if endswith(f, ".jl")])
    filter!(!=("OptimalControlModels"), core)
    dirs = [joinpath(src, d) for d in readdir(src) if isdir(joinpath(src, d))]
    isdir(joinpath(root, "test", "domains")) &&
        push!(dirs, joinpath(root, "test", "domains"))
    qualified = Regex("\\b(" * join(core, "|") * ")\\.(@?\\w+!?)")
    found = Dict{String,Vector{String}}()
    add!(m, x, file) = push!(get!(found, "$m.$x", String[]), relpath(file, root))
    for dir in dirs, (path, _, names) in walkdir(dir), n in names
        endswith(n, ".jl") || continue
        file = joinpath(path, n)
        s = read(file, String)
        for u in eachmatch(
            r"using\s+(?:\.\.|OptimalControlModels\.)(\w+)\s*:\s*((?:[^\n]*,\s*\n)*[^\n]*)",
            s,
        )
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

const DOMAIN_NAMES = Set([
    OptimalControlModels.DOMAIN_INTERFACE.hooks...,
    OptimalControlModels.DOMAIN_INTERFACE.helpers...,
])

# Whether "M.x" is a name of the core that a domain may not use: defined in the submodule
# `M`, not a module, neither public nor in the domain interface.
function forbidden(mx)
    m, x = split(mx, '.'; limit=2)
    M = getfield(OptimalControlModels, Symbol(m))
    s = Symbol(x)
    isdefined(M, s) || return false          # a word of a comment
    getfield(M, s) isa Module && return false
    (Base.ispublic(M, s) || Base.ispublic(OptimalControlModels, s)) && return false
    return !(mx in DOMAIN_NAMES)
end

@testset "domain submodules use the public API and the domain interface" begin
    VERSION < v"1.11" && return @test_skip false    # `public` is read from Julia 1.11 on
    root = pkgdir(OptimalControlModels)
    uses = domain_uses(root)
    bad = sort!(["$mx in $(join(unique(fs), ", "))" for (mx, fs) in uses if forbidden(mx)])
    isempty(bad) || @error "internal names of the core used by a domain submodule; " *
        "add them to the domain interface (OptimalControlModels.DOMAIN_INTERFACE) or use the " *
        "public API" bad
    @test isempty(bad)
    # each name of the domain interface exists, is internal, and is used by a domain
    for mx in DOMAIN_NAMES
        m, x = split(mx, '.'; limit=2)
        M = getfield(OptimalControlModels, Symbol(m))
        @test isdefined(M, Symbol(x))
        @test !Base.ispublic(M, Symbol(x))
        @test haskey(uses, mx)
    end
    @test isempty(
        intersect(
            OptimalControlModels.DOMAIN_INTERFACE.hooks,
            OptimalControlModels.DOMAIN_INTERFACE.helpers,
        ),
    )
    # the guard itself
    @test forbidden("Syntax.walk_expr_not_a_name") == false
    @test forbidden("Constraints.check_bounds") == false        # public
    @test forbidden("Constraints._missing_method")                # internal, not listed
end
