# Guards on the sources themselves.

# The Julia and Markdown files of the package, its tests and its documentation, built
# or downloaded files left out.
function source_files(root)
    files = String[]
    for dir in ("src", "test", "docs"), (path, dirs, names) in walkdir(joinpath(root, dir))
        filter!(d -> !(d in ("build", "node_modules", ".vitepress")), dirs)
        for n in names
            (endswith(n, ".jl") || endswith(n, ".md")) && push!(files, joinpath(path, n))
        end
    end
    return files
end

# Each line of `files` that matches `pattern`, as "path:line: text".
function matching_lines(files, pattern, root)
    found = String[]
    for f in files, (i, l) in enumerate(eachline(f))
        occursin(pattern, l) && push!(found, "$(relpath(f, root)):$i: $(strip(l))")
    end
    return found
end

@testset "no import (MOD3)" begin
    root = pkgdir(OptimalControlModels)
    found = matching_lines(source_files(root), r"^\s*import\s", root)
    isempty(found) || @error "`import` found; write `using X: X` and extend `X.f`" found
    @test isempty(found)
end
