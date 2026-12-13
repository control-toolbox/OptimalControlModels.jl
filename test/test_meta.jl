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

include("domain_scan.jl")

@testset "domain submodules use the public API and the domain interface" begin
    VERSION < v"1.11" && return @test_skip false    # `public` is read from Julia 1.11 on
    root = pkgdir(OptimalControlModels)
    uses = domain_uses(root)
    listed = domain_interface()
    bad = sort!([
        "$mx in $(join(unique(fs), ", "))" for
        (mx, fs) in uses if internal_name(mx) && !(mx in listed)
    ])
    isempty(bad) ||
        @error "internal names of the core used by a domain submodule: add them to " *
            "OptimalControlModels.DOMAIN_INTERFACE, or use the public API" bad
    @test isempty(bad)
    # the names of an internal module are listed or qualified, never hidden
    hidden = hidden_imports(root)
    isempty(hidden) ||
        @error "bare `using`, or another name, of an internal module in a domain: " *
            "list the names taken (`using ..Resolution: resolve`) or qualify them" hidden
    @test isempty(hidden)
    # each name of the domain interface is internal and used by a domain
    for mx in listed
        @test internal_name(mx)
        @test haskey(uses, mx)
    end
    (; hooks, helpers) = OptimalControlModels.DOMAIN_INTERFACE
    @test isempty(intersect(hooks, helpers))
    @test issorted(collect(hooks)) && issorted(collect(helpers))
    # the guard itself
    @test !internal_name("Syntax.not_a_name")                # a word of a comment
    @test !internal_name("Constraints.check_bounds")         # public
    @test internal_name("Constraints._missing_method")       # internal
    @test internal_name("Resolution.resolve")                # exported by an internal module
    for l in (
        "using ..Resolution",
        "using ..Resolution: Resolution as R",
        "const R = OptimalControlModels.Resolution",
        "    R = Resolution",
        "let S = 1, R = Resolution",
        "S, R = Syntax, OptimalControlModels.Resolution",
        "f = getfield(OptimalControlModels.Resolution, :walk)",
    )
        @test hides_module(l, "Resolution")
    end
    for l in (
        "using ..Resolution: Resolution, resolve",
        "n = Resolution.constant(r, \"the order\")",
        "x == Resolution",
        "r = Resolutions",
    )
        @test !hides_module(l, "Resolution")
    end
    @test code_text("x = 1 # Resolution.resolve\n\"\"\"Syntax.walk\"\"\"") == "x = 1 \n\"\""
    @test code_text("a = \"#\"; # c") == "a = \"#\"; "
end
