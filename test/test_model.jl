module ModelTests

using SimulationLink, Test

# A block with whatever ports a test needs.
struct Ports <: AbstractBlock
    ins::Tuple
    outs::Tuple
end
SimulationLink.inports(b::Ports) = b.ins
SimulationLink.outports(b::Ports) = b.outs

source(; kw...) = Ports((), (Port(:out; kw...),))
sink(; kw...) = Ports((Port(:in; kw...),), ())

function example()
    m = Model("example")
    add!(m, "source", Constant(3))
    add!(m, "gain", Gain(2))
    add!(m, "speed", Integrator())
    return m
end

function pair(from, to)
    m = Model("pair")
    add!(m, "a", from)
    add!(m, "b", to)
    return m
end

@testset "a complete model" begin
    m = example()
    @test connect!(m, "source.out" => "gain.in") === m
    connect!(m, "gain.out" => "speed.in")
    @test check_model(m)
    @test m.names == ["source", "gain", "speed"]
    @test m.sources == Dict((2, 1) => (1, 1), (3, 1) => (2, 1))
    @test sprint(show, m) == "Model(\"example\") with 3 block(s) and 2 connection(s)"
    @test check_model(Model("empty"))
end

@testset "fan-out and feedback" begin
    m = example()
    connect!(m, "source.out" => "gain.in")
    connect!(m, "source.out" => "speed.in")
    @test check_model(m)

    m = Model("feedback")
    add!(m, "x", Integrator(1))
    connect!(m, "x.out" => "x.in")
    @test check_model(m)
end

@testset "ports are told apart" begin
    m = pair(Ports((), (Port(:p), Port(:q))), Ports((Port(:r), Port(:s)), ()))
    connect!(m, "a.q" => "b.r")
    connect!(m, "a.p" => "b.s")
    @test m.sources == Dict((2, 1) => (1, 2), (2, 2) => (1, 1))
end

@testset "block names" begin
    m = example()
    add!(m, "θ_dot", Gain(1))
    @test_throws "already has a block named `gain`" add!(m, "gain", Gain(1))
    for bad in ("", "a.b", "a/b", "a b", "1a")
        @test_throws "invalid block name" add!(m, bad, Gain(1))
    end
    @test length(m.blocks) == 4
end

@testset "malformed blocks are rejected" begin
    m = Model("bad")
    @test_throws "unique" add!(m, "b", Ports((Port(:in), Port(:in)), ()))
    @test isempty(m.blocks) && isempty(m.names) && isempty(m.numbers)
end

@testset "bad connections" begin
    m = example()
    connect!(m, "source.out" => "gain.in")
    before = copy(m.sources)
    @test_throws "no block named `gian`; it has `source`, `gain`, `speed`" connect!(m, "gian.out" => "speed.in")
    @test_throws "no input named `input`; it has `in`" connect!(m, "gain.out" => "speed.input")
    @test_throws "no output named `x`; it has `out`" connect!(m, "gain.x" => "speed.in")
    @test_throws "it has no inputs" connect!(m, "gain.out" => "source.in")
    @test_throws "`speed.in` is an input, but an output is needed" connect!(m, "speed.in" => "gain.out")
    @test_throws "`speed.out` is an output, but an input is needed" connect!(m, "gain.out" => "speed.out")
    @test_throws "already driven by `source.out`" connect!(m, "speed.out" => "gain.in")
    for bad in ("gain", "gain.", ".out", "a.b.c", "")
        @test_throws "write it as \"block.port\"" connect!(m, bad => "speed.in")
    end
    @test m.sources == before
end

@testset "sizes, units and frames" begin
    @test_throws "scalar and 3-element vector" connect!(
        pair(source(), sink(size = (3,))), "a.out" => "b.in")
    @test_throws "2×3 matrix and 3×2 matrix" connect!(
        pair(source(size = (2, 3)), sink(size = (3, 2))), "a.out" => "b.in")
    @test_throws "units differ, `deg` and `rad`" connect!(
        pair(source(unit = "deg"), sink(unit = "rad")), "a.out" => "b.in")
    @test_throws "frames differ, `body` and `wind`" connect!(
        pair(source(frame = "body"), sink(frame = "wind")), "a.out" => "b.in")

    for (from, to) in (
            (source(unit = "rad", frame = "body"), sink(unit = "rad", frame = "body")),
            (source(unit = "rad", frame = "body"), sink()),
            (source(), sink(unit = "rad", frame = "body")))
        @test check_model(connect!(pair(from, to), "a.out" => "b.in"))
    end
end

@testset "unconnected inputs are all reported" begin
    m = example()
    @test_throws "unconnected inputs: `gain.in`, `speed.in`" check_model(m)
    connect!(m, "source.out" => "gain.in")
    @test_throws "unconnected inputs: `speed.in`" check_model(m)
end

end
