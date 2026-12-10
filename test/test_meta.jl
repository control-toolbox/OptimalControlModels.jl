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
