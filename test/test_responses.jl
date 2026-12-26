module TestResponses

using SimulationLink, Test

function model(A, B, C, D = zeros(size(C, 1), size(B, 2)); period = 0.0)
    LinearModel(A, B, C, D, period,
        ["x$k" for k in axes(A, 1)], ["u$k" for k in axes(B, 2)], ["y$k"
                                                                   for k in axes(C, 1)], String[])
end
# num / den, highest power first
function transfer(num, den; period = 0.0)
    m = Model("t")
    add!(m, "u", Inport())
    add!(m, "y", Outport())
    add!(m, "g", period == 0 ? TransferFunction(num, den) :
                 DiscreteTransferFunction(num, den, period))
    connect!(m, "u.out" => "g.in")
    connect!(m, "g.out" => "y.in")
    return linearise(m)
end
value(num, den, s) = evalpoly(s, reverse(num)) / evalpoly(s, reverse(den))

@testset "frequency response" begin
    for (num, den) in (([1], [1, 1]), ([2, 1], [1, 0.4, 4]), ([1, 0, 1], [1, 3, 3, 1]),
        ([5000], [1, 5001, 5000]), ([3], [1, 0.0001, 1]))
        r = frequency_response(transfer(num, den))
        exact = [value(num, den, w * im) for w in r.frequency]
        @test r.response[:, 1, 1] ≈ exact rtol = 1e-6
        some = abs.(exact) .> 1e-9        # where it is 0, only rounding is left
        @test count(!, some) <= 1
        @test r.magnitude[some, 1, 1] ≈ 20 .* log10.(abs.(exact[some])) atol = 1e-2
        @test all(<(0.05), abs.(rem.(r.phase[some, 1, 1] .- rad2deg.(angle.(exact[some])), 360, RoundNearest)))
        @test issorted(r.frequency) && allunique(r.frequency)
    end
    # The range covers everything that happens, and a narrow peak is found.
    r = frequency_response(transfer([5000], [1, 5001, 5000]))
    @test r.frequency[1] <= 0.2 && r.frequency[end] >= 25_000
    r = frequency_response(transfer([1], [1, 0.0002, 1]))
    @test maximum(r.magnitude) ≈ 20log10(5000) atol = 0.05

    # Chosen frequencies, in the order given.
    r = frequency_response(transfer([1], [1, 1]), [10, 1])
    @test r.frequency == [10, 1] && r.magnitude[2] ≈ -20log10(sqrt(2)) &&
          r.phase[:, 1, 1] ≈ [-atand(10), -45]
end

@testset "phase without jumps" begin
    ends(num, den) = (
        p = frequency_response(transfer(num, den), [1e-4, 1e5]).phase; (p[1], p[2]))
    near(a, b) = all(isapprox.(a, b; atol = 0.5))
    @test near(ends([1], [1, 0]), (-90, -90))
    @test near(ends([-1], [1, 0]), (90, 90))
    @test near(ends([1], [1, 1, 0, 0]), (-180, -270))
    @test near(ends([1], [1, 3, 3, 1, 0]), (-90, -360))
    @test near(ends([-1], [1, 1]), (180, 90))
    @test near(ends([1, 0], [1, 1]), (90, 0))
    @test near(ends([1], [1, 1e-5, 1]), (0, -180))
    @test near(ends([1], [1, 0, 1]), (0, -180))           # undamped
    @test near(ends([-1, 1], [1, 2, 1]), (0, -270))       # a zero on the right
    for l in (transfer([1], [1, 3, 3, 1, 0]), transfer([1], [1, 1e-3, 1]))
        @test maximum(abs, diff(frequency_response(l).phase[:, 1, 1])) < 60
    end
end

@testset "sampled" begin
    T = 0.1
    l = transfer([0.2, 0.1], [1, -0.7, 0.2]; period = T)
    r = frequency_response(l)
    @test r.response[:, 1, 1] ≈
          [value([0.2, 0.1], [1, -0.7, 0.2], cis(w * T)) for w in r.frequency]
    @test r.frequency[end] ≈ π / T
    @test_throws "must not exceed" frequency_response(l, [40])

    s = step_response(l; stop = 2)
    y = zeros(21)
    u(k) = k >= 1 ? 1.0 : 0.0
    for k in 1:21
        y[k] = 0.7 * (k > 1 ? y[k - 1] : 0) - 0.2 * (k > 2 ? y[k - 2] : 0) + 0.2u(k - 1) +
               0.1u(k - 2)
    end
    @test s.time ≈ 0:T:2 && s.response[:, 1, 1] ≈ y
    @test step_response(l).response[end] ≈ 0.6 rtol = 1e-2
    # A delay of one sample has a pole at 0.
    @test step_response(transfer([1], [1, 0]; period = T)).response[1:3] == [0, 1, 1]
end

@testset "step response" begin
    r = step_response(transfer([3], [2, 1]))
    @test r.response[:, 1, 1] ≈ 3 .* (1 .- exp.(-r.time ./ 2)) atol = 1e-7
    @test 8 < r.time[end] < 20
    z, w = 0.1, 5
    r = step_response(transfer([w^2], [1, 2z * w, w^2]); stop = 7)
    d = w * sqrt(1 - z^2)
    @test r.time[end] == 7
    @test r.response[:, 1, 1] ≈
          (@. 1 - exp(-z * w * r.time) * (cos(d * r.time) + z * w / d * sin(d * r.time))) atol = 1e-6
    @test step_response(transfer([1], [1, 0])).response[end] ≈ 10
    @test 50 < step_response(transfer([1], [1, -1])).response[end] < 1000       # unstable, but in range
    @test step_response(transfer([1], [1, 0, 1])).time[end] < 200               # never settles
    @test_throws "positive" step_response(transfer([1], [1, 1]); stop = 0)
end

@testset "several signals, and none" begin
    A, B, C, D = [-1.0 0; 0 -10], [1.0 0; 0 2], [1.0 0; 0 1; 1 1], [0.0 0; 0 0; 0 5]
    l = model(A, B, C, D)
    r, s = frequency_response(l, [2.0]), step_response(l; stop = 3)
    @test r.response[1, :, :] ≈ [1/(2im+1) 0; 0 2/(2im+10); 1/(2im+1) 5+2/(2im+10)]
    @test r.magnitude[1, 1, 2] == -Inf && isnan(r.phase[1, 1, 2])
    @test s.response[1, :, :] == D &&
          s.response[end, :, :] ≈ [1-exp(-3) 0; 0 0.2; 1-exp(-3) 5.2]

    l = model(zeros(0, 0), zeros(0, 1), zeros(1, 0), [-2.0;;])
    @test frequency_response(l).response ==
          fill(-2, length(frequency_response(l).frequency), 1, 1)
    @test all(≈(180), frequency_response(l).phase) && all(==(-2), step_response(l).response)
end

@testset "against a run of the full model" begin
    m = load_model(joinpath(pkgdir(SimulationLink), "examples", "aircraft_trim_harness.toml"))
    spec = operspec(m)
    spec.states["aircraft/altitude"].known = true
    spec.outputs["speed"].y = 60
    spec.outputs["speed"].known = true
    op = findop(m, spec)
    l = linearise(m, "elevator.out", "speed.in"; at = op)
    r = step_response(l; stop = 5)
    small = 1e-4
    run = simulate(m; from = op, stop = 5,
        inputs = ["elevator" => op["elevator"] + small, "throttle" => op["throttle"]])
    @test (run["speed.in"][end] - op["speed"]) / small ≈ r.response[end] rtol = 0.01
end

end
