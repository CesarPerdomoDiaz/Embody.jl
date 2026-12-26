module OrderTests

using SimulationLink, Test

# One output and several inputs, each with a chosen feedthrough.
struct Node <: AbstractBlock
    ft::Tuple
end
SimulationLink.inports(b::Node) = ntuple(i -> Port(Symbol(:in, i)), length(b.ft))
SimulationLink.outports(::Node) = (Port(:out),)
SimulationLink.feedthrough(b::Node) = b.ft

function build(blocks, connections)
    m = Model("test")
    foreach(b -> add!(m, b...), blocks)
    foreach(c -> connect!(m, c), connections)
    return m
end

@testset "blocks follow what they depend on" begin
    m = build(["b" => Gain(1), "a" => Gain(1), "source" => Constant(1)],
        ["source.out" => "a.in", "a.out" => "b.in"])
    @test execution_order(m) == ["source", "a", "b"]
    @test execution_order(Model("empty")) == String[]
end

@testset "ties keep the order added" begin
    @test execution_order(build([n => Constant(1) for n in ("c", "a", "b")], [])) ==
          ["c", "a", "b"]

    # `late` becomes ready before `z`, but was added after it.
    m = build(
        ["z" => Constant(1), "late" => Gain(1), "s" => Constant(1), "y" => Constant(1)],
        ["s.out" => "late.in"])
    @test execution_order(m) == ["z", "s", "late", "y"]
end

@testset "a block without feedthrough breaks a loop" begin
    m = build(["gain" => Gain(-1), "x" => Integrator(1)],
        ["x.out" => "gain.in", "gain.out" => "x.in"])
    @test execution_order(m) == ["x", "gain"]
    @test check_model(m)
end

@testset "feedthrough is per input" begin
    connections = ["n.out" => "g.in", "g.out" => "n.in2", "s.out" => "n.in1"]
    blocks(ft) = ["g" => Gain(1), "n" => Node(ft), "s" => Constant(1)]
    @test execution_order(build(blocks((true, false)), connections)) == ["s", "n", "g"]
    @test_throws "algebraic loop" execution_order(build(blocks((false, true)), connections))
end

@testset "one block feeding two inputs of another" begin
    m = build(["n" => Node((true, true)), "s" => Constant(1)],
        ["s.out" => "n.in1", "s.out" => "n.in2"])
    @test execution_order(m) == ["s", "n"]
end

@testset "algebraic loops name the blocks in the loop" begin
    m = build(["g" => Gain(1)], ["g.out" => "g.in"])
    @test_throws "algebraic loop: `g` → `g`." execution_order(m)

    # `before` feeds the loop and `after` hangs off it; neither is part of it.
    m = build(
        ["after" => Gain(1), "before" => Constant(1), "a" => Node((true, true)),
            "b" => Gain(1), "c" => Gain(1)],
        ["before.out" => "a.in1", "c.out" => "a.in2", "a.out" => "b.in",
            "b.out" => "c.in", "b.out" => "after.in"])
    @test_throws "algebraic loop: `a` → `b` → `c` → `a`." execution_order(m)
    @test_throws "algebraic loop" check_model(m)
end

@testset "random models" begin
    for _ in 1:100
        n = 20
        rank = sortperm(rand(n))  # connections only go from lower to higher rank
        connections = Pair{String, String}[]
        edges = Tuple{Int, Int}[]
        for i in 1:n, p in 1:3

            j = rand(1:n)
            rank[j] < rank[i] || continue
            push!(connections, "b$j.out" => "b$i.in$p")
            push!(edges, (j, i))
        end
        m = build(["b$i" => Node((true, true, true)) for i in 1:n], connections)
        order = execution_order(m)
        @test sort(order) == sort(m.names)
        position = Dict(name => k for (k, name) in enumerate(order))
        @test all(position["b$j"] < position["b$i"] for (j, i) in edges)
    end
end

@testset "a long chain added backwards" begin
    n = 5000
    m = build(["b$i" => Node((true,)) for i in n:-1:1],
        ["b$i.out" => "b$(i + 1).in1" for i in 1:(n - 1)])
    @test execution_order(m) == ["b$i" for i in 1:n]
end

end
