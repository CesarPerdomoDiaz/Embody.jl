module NonlinearTests

using SimulationLink, Test
mean(v) = sum(v) / length(v)
std(v) = sqrt(mean(abs2.(v .- mean(v))))

function driven(block, input = Sine(amplitude = 2.0, frequency = 1.0); options...)
    model = Model("t")
    add!(model, "u", input)
    add!(model, "b", block)
    connect!(model, "u.out" => "b.in")
    return simulate(model; stop = 10, options...)
end
function source(block; stop = 10, options...)
    model = Model("t")
    add!(model, "b", block)
    add!(model, "x", Integrator())
    connect!(model, "b.out" => "x.in")
    return simulate(model; stop, options...)
end

@testset "all follow the rules for blocks" begin
    foreach(check_block,
        (SignalGenerator(), SignalGenerator("sawtooth"), Noise(), Noise(size = (3,)),
            Quantiser(), Quantiser(0.5; size = (2,)), Relay(), Backlash(), Backlash(1; size = (2,))))
    @test_throws ArgumentError SignalGenerator("round")
    @test_throws ArgumentError Quantiser(0)
    @test_throws ArgumentError Relay(0, 1)
    @test_throws ArgumentError Backlash(-1)
end

@testset "signal generator" begin
    # High for a quarter of each period, so the mean is -0.5; the solver must stop at each edge.
    result = source(SignalGenerator("square"; frequency = 2, width = 0.25))
    @test result["x"][end] ≈ -5 atol = 1e-6
    for wave in ("triangle", "sawtooth")
        result = source(SignalGenerator(wave; amplitude = 3))
        @test all(<=(3 + 1e-9), abs.(result["b"]))
        @test maximum(result["b"]) > 2.5 && minimum(result["b"]) < -2.5
        @test abs(result["x"][end]) < 0.02
    end
end

@testset "noise" begin
    result = source(Noise(2, 0.01; mean = 5, size = ()); stop = 100, step = 0.01)
    @test mean(result["b"]) ≈ 5 atol = 0.1
    @test std(result["b"]) ≈ 2 rtol = 0.05
    @test source(Noise(2, 0.01))["b"] == source(Noise(2, 0.01))["b"]
    @test source(Noise(2, 0.01; seed = 1))["b"] != source(Noise(2, 0.01; seed = 2))["b"]
end

@testset "quantiser, relay and backlash" begin
    result = driven(Quantiser(0.5))
    @test all(v -> v ≈ 0.5 * round(v / 0.5), result["b"])
    @test maximum(abs, result["b"] - result["u"]) <= 0.25 + 1e-6

    # On above 1 and off below -1.
    result = driven(Relay(1, -1; on_value = 10, off_value = -10))
    @test Set(result["b"]) == Set([10, -10])
    @test all((result["u"] .<= 1 + 1e-6) .| (result["b"] .== 10) .|
              [true; diff(result["b"]) .!= 0])
    turns = count(!=(0), diff(result["b"]))
    @test turns == 4

    # The output follows half the width behind.
    result = driven(Backlash(1); maxstep = 0.01)
    late = result.time .> 1
    @test maximum(result["b"][late]) ≈ 1.5 atol = 1e-4
    @test minimum(result["b"][late]) ≈ -1.5 atol = 1e-4
    @test maximum(abs, result["b"] - result["u"]) <= 0.5 + 1e-6
end

@testset "backlash pushed one way and then the other within a step" begin
    # Steps that end at every turn of the input leave only the change of side to find.
    turns = [(2k - 1) * pi / 6 for k in 1:9]
    model = Model("t")
    add!(model, "u", Inport())
    add!(model, "b", Backlash(0.5))
    connect!(model, "u.out" => "b.in")
    times = sort!([collect(0:0.05:10); turns])
    result = simulate(model; stop = 10, inputs = ["u" => (times, 2 .* sin.(3 .* times))])
    output = 0.0
    for t in 0:1e-4:10
        k = clamp(searchsortedlast(times, t), 1, length(times) - 1)
        u = 2sin(3times[k]) +
            (t - times[k]) / (times[k + 1] - times[k]) *
            (2sin(3times[k + 1]) - 2sin(3times[k]))
        output = clamp(output, u - 0.25, u + 0.25)
        t % 0.5 < 1e-9 && @test signal_at(result, "b", t) ≈ output atol = 1e-3
    end
end

@testset "a relay keeps its position in an operating point" begin
    model = Model("t")
    add!(model, "u", Sine(amplitude = 2.0))
    add!(model, "r", Relay(1, -1; on_value = 5))
    add!(model, "y", Outport())
    connect!(model, "u.out" => "r.in")
    connect!(model, "r.out" => "y.in")
    point = operating_point(model; time = 3.0)              # between the two switching points
    @test point["r.out"] == 5
    result = simulate(model; from = point, start = 3.0, stop = 5)
    @test result["r.out"][1] == 5 && result["r.out"][end] == 0
    # The input decides if it is beyond a switching point: at 4.5 s it is below -1.
    @test simulate(model; from = point, start = 4.5, stop = 4.6)["r.out"][1] == 0
    @test simulate(model; start = 3.0, stop = 3.1)["r.out"][1] == 0

    # Also in the form used for trimming and linearising.
    model = Model("t")
    add!(model, "u", Sine(amplitude = 2.0))
    add!(model, "r", Relay(1, -1))
    add!(model, "p", Product())
    add!(model, "x", Inport())
    add!(model, "y", Outport())
    for connection in ("u.out" => "r.in", "r.out" => "p.in1", "x.out" => "p.in2", "p.out" => "y.in")
        connect!(model, connection)
    end
    @test linearise(model, operating_point(model; time = 3.0)).D == [1;;]
    @test linearise(model).D == [0;;]
end

@testset "noise counts as its mean when trimming and linearising" begin
    model = Model("t")
    add!(model, "u", Inport())
    add!(model, "n", Noise(1.0, 0.1; mean = 2))
    add!(model, "e", Sum())
    add!(model, "x", TransferFunction([1], [1, 1]))
    add!(model, "y", Outport())
    for connection in ("u.out" => "e.in1", "n.out" => "e.in2", "e.out" => "x.in", "x.out" => "y.in")
        connect!(model, connection)
    end
    system = linearise(model)
    @test system.period == 0 && system.poles ≈ [-1]
    @test trim(model)["y"] ≈ 2
    @test trim(model; free = ["u.out"], targets = ["y" => 5])["u.out"] ≈ 3
    spec = operspec(model)
    spec.inputs["u"].known = true
    point = findop(model, spec)
    @test point.converged && point["y"] ≈ 2
    # A run from a trimmed point has the usual noise, and one from a later point goes on with it.
    whole = simulate(model; stop = 2, step = 0.01)
    @test simulate(model; from = point, stop = 2, step = 0.01)["n.out"] == whole["n.out"]
    half = simulate(model; from = operating_point(model; time = 0.95), start = 0.95, stop = 0.96)
    @test half["n.out"][1] == signal_at(whole, "n.out", 0.99) ||
          half["n.out"][1] == signal_at(whole, "n.out", 1.0)
end

end
