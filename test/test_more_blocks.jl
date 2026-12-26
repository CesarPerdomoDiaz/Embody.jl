module MoreBlockTests

# Sine, Sum, Product, Saturation, Mux and Demux.
using SimulationLink, Test
using SimulationLink: inports, outports, outputs!

# All outputs of a stateless block, for number type T.
function outputs(b, inputs...; t = 0.0, T = Float64)
    @test check_block(b)
    y = map(p -> zeros(T, p.size), outports(b))
    outputs!(y, b, T[], T[], inputs, t)
    return y
end

function build(blocks, connections)
    m = Model("test")
    foreach(b -> add!(m, b...), blocks)
    foreach(c -> connect!(m, c), connections)
    return m
end

portnames(ports) = map(p -> p.name, ports)
const M = [1.0 2.0; 3.0 4.0]

@testset "Sine" begin
    b = Sine(amplitude = 2, frequency = 3, phase = 0.5, bias = 1)
    for t in (0.0, 0.4, 7.0)
        @test outputs(b; t)[1][] ≈ 2sin(3t + 0.5) + 1
    end

    m = build(["s" => Sine(frequency = 2), "x" => Integrator()], ["s.out" => "x.in"])
    r = simulate(m; stop = 10)
    @test r["x.out"] ≈ (1 .- cos.(2 .* r.time)) ./ 2 atol = 1e-5
end

@testset "Sum" begin
    a, b, c = fill(5.0), fill(3.0), fill(1.5)
    @test outputs(Sum(), a, b)[1][] == 8
    @test outputs(Sum("+-"), a, b)[1][] == 2
    @test outputs(Sum("-+-"), a, b, c)[1][] == -3.5
    @test outputs(Sum("+-"; size = (2, 2)), 3M, M)[1] == 2M
    @test portnames(inports(Sum("++-"))) == (:in1, :in2, :in3)
    for bad in ("", "+*", "+ -")
        @test_throws "Sum needs one `+` or `-` per input" Sum(bad)
    end
end

@testset "Product" begin
    a, b, c = fill(6.0), fill(3.0), fill(4.0)
    @test outputs(Product(), a, b)[1][] == 18
    @test outputs(Product("*/"), a, b)[1][] == 2
    @test outputs(Product("/*"), b, a)[1][] ≈ 2
    @test outputs(Product("***"), a, b, c)[1][] == 72
    # Element by element, not a matrix product.
    @test outputs(Product(size = (2, 2)), M, M)[1] == M .* M
    @test outputs(Product("*/"), a, fill(0.0))[1][] == Inf
    @test_throws "Product needs one `*` or `/` per input" Product("+")
end

@testset "Saturation" begin
    b = Saturation(-1, 2)
    @test [outputs(b, fill(v))[1][] for v in (-5.0, -1.0, 0.5, 2.0, 9.0)] ==
          [-1, -1, 0.5, 2, 2]
    @test isnan(outputs(b, fill(NaN))[1][])  # a fault upstream must stay visible
    @test outputs(Saturation(0, Inf; size = (3,)), [-1.0, 0.0, 1e9])[1] == [0, 0, 1e9]
    @test_throws "lower limit" Saturation(2, 1)
    @test_throws "lower limit" Saturation(NaN, 1)
end

@testset "Mux and Demux" begin
    @test outputs(Mux(3), fill(1.0), fill(2.0), fill(3.0))[1] == [1, 2, 3]
    @test outputs(Mux((2,), (), (1,)), [1.0, 2.0], fill(3.0), [4.0])[1] == [1, 2, 3, 4]
    @test map(collect, outputs(Demux(2), [1.0, 2.0])) == (fill(1.0), fill(2.0))
    @test outputs(Demux((2,), ()), [1.0, 2.0, 3.0]) == ([1, 2], fill(3.0))
    @test outputs(Demux(1), [7.0])[1][] == 7
    @test portnames(inports(Mux(2))) == (:in1, :in2)
    @test portnames(outports(Demux(2))) == (:out1, :out2)
    for B in (Mux, Demux)
        @test_throws "at least one part" B(0)
        @test_throws "scalar or a vector" B((2, 2))
    end
end

@testset "other number types pass through" begin
    third = big(1) / 3
    b = fill(third)
    @test outputs(Sum("+-"), b, fill(big(0.0)); T = BigFloat)[1][] == third
    @test outputs(Product(), b, fill(big(1.0)); T = BigFloat)[1][] == third
    @test outputs(Saturation(0, 1), b; T = BigFloat)[1][] == third
    @test outputs(Mux(1), b; T = BigFloat)[1] == [third]
    @test outputs(Demux(1), [third]; T = BigFloat)[1][] == third
end

@testset "feedback loop with a control error" begin
    # x' = 5 (r - x), following a step.
    m = build(
        ["r" => Step(time = 1), "error" => Sum("+-"), "k" => Gain(5), "x" => Integrator()],
        ["r.out" => "error.in1", "x.out" => "error.in2",
            "error.out" => "k.in", "k.out" => "x.in"])
    r = simulate(m; stop = 4)
    @test r["x.out"] ≈ [t < 1 ? 0.0 : 1 - exp(-5(t - 1)) for t in r.time] atol = 1e-5
end

@testset "a nonlinear model" begin
    # x' = -x^2 from 1, so x = 1 / (1 + t).
    m = build(["x" => Integrator(1), "sq" => Product(), "neg" => Gain(-1)],
        ["x.out" => "sq.in1", "x.out" => "sq.in2",
            "sq.out" => "neg.in", "neg.out" => "x.in"])
    r = simulate(m; stop = 5)
    @test r["x.out"] ≈ 1 ./ (1 .+ r.time) atol = 1e-5
end

@testset "a saturated signal in a simulation" begin
    # A ramp limited at 1, integrated: t^2/2 up to t = 1, then t - 1/2.
    m = build(
        ["one" => Constant(1), "ramp" => Integrator(), "sat" => Saturation(-1, 1),
            "x" => Integrator()],
        ["one.out" => "ramp.in", "ramp.out" => "sat.in", "sat.out" => "x.in"])
    r = simulate(m; stop = 3)
    @test r["sat.out"] ≈ min.(r.time, 1)
    @test r["x.out"] ≈ [t < 1 ? t^2 / 2 : t - 1 / 2 for t in r.time] atol = 1e-4
end

@testset "Mux and Demux in a simulation" begin
    m = build(
        ["a" => Constant(1), "b" => Constant(-2), "mux" => Mux(2),
            "x" => Integrator([0, 0]), "demux" => Demux(2)],
        ["a.out" => "mux.in1", "b.out" => "mux.in2",
            "mux.out" => "x.in", "x.out" => "demux.in"])
    r = simulate(m; stop = 3)
    @test r["demux.out1"] ≈ r.time
    @test r["demux.out2"] ≈ -2 .* r.time
end

@testset "evaluation does not allocate" begin
    warm(y, b, u, x) = (
        outputs!(y, b, x, x, u, 0.0); @allocated outputs!(y, b, x, x, u, 0.0))
    for b in (Sine(), Sum("+-+"; size = (3,)), Product("*/"; size = (3,)),
        Saturation(-1, 1; size = (3,)), Mux((3,), (), (2,)), Demux((3,), (), (2,)))
        y, u = map(p -> zeros(p.size), outports(b)), map(p -> ones(p.size), inports(b))
        warm(y, b, u, Float64[])
        @test warm(y, b, u, Float64[]) == 0
    end
end

end
