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

end
