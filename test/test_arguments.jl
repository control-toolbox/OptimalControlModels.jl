using OptimalControlModels.Arguments:
    AbstractArgument, TimeArgument, StateArgument, ControlArgument, VariableArgument,
    ArgumentLayout, path_slots, endpoint_slots, default_components, check_names,
    argument_names

@testset "default components" begin
    @test default_components("x", 1) == ["x"]
    @test default_components("x", 3) == ["x₁", "x₂", "x₃"]
    @test default_components("u", 12)[end] == "u₁₂"
    @test default_components("v", 10)[10] == "v₁₀"
    @test_throws IncorrectArgument default_components("x", 0)
end

@testset "arguments" begin
    t = TimeArgument("t")
    @test t isa AbstractArgument
    @test name(t) == "t" && dimension(t) == 1 && components(t) == ["t"]
    x = StateArgument("x", ["q", "p"])
    @test name(x) == "x" && dimension(x) == 2 && components(x) == ["q", "p"]
    @test x == StateArgument("x", ["q", "p"])
    @test x != StateArgument("y", ["q", "p"])
    u = ControlArgument("u", ["u"])
    @test dimension(u) == 1
    v = VariableArgument("v", ["tf", "a"])
    @test dimension(v) == 2
    @test argument_names(u) == ["u"]
    @test argument_names(x) == ["x", "q", "p"]
    @test argument_names(t) == ["t"]
end

@testset "names" begin
    @test isempty(check_names(["t" => "time", "x" => "state", "u" => "control"]))
    issues = check_names(["t" => "time", "x" => "state", "x" => "control"])
    @test length(issues) == 1
    @test occursin("\"x\"", issues[1].reason)
    @test occursin("state", issues[1].reason) && occursin("control", issues[1].reason)
    @test isempty(check_names([]))
    @test length(check_names([split("x y")[1] => "state", "x" => :control])) == 1
end

@testset "hash consistent with ==" begin
    @test length(unique([StateArgument("x", ["q"]), StateArgument("x", ["q"])])) == 1
    @test length(Set([ArgumentLayout(), ArgumentLayout()])) == 1
    @test Dict(ArgumentLayout() => 1)[ArgumentLayout()] == 1
end

@testset "layout" begin
    l = ArgumentLayout()
    @test path_slots(l) == (:t, :x, :u, :v)
    @test endpoint_slots(l) == (:x0, :xf, :v)
    lλ = ArgumentLayout([:λ])
    @test path_slots(lλ) == (:t, :x, :u, :v, :λ)
    @test endpoint_slots(lλ) == (:x0, :xf, :v, :λ)
    @test l == ArgumentLayout()
end
