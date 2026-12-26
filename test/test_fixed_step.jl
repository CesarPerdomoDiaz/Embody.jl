module FixedStepTests

using SimulationLink, Test

function build(blocks, connections)
    m = Model("test")
    foreach(b -> add!(m, b...), blocks)
    foreach(c -> connect!(m, c), connections)
    return m
end

# x'' = -x, starting at x = 1.
function oscillator()
    build(["v" => Integrator(), "x" => Integrator(1), "k" => Gain(-1)],
        ["v.out" => "x.in", "x.out" => "k.in", "k.out" => "v.in"])
end

@testset "each method has its order of accuracy" begin
    worst(method, step) = (r = simulate(oscillator(); stop = 2, step, method);
        maximum(abs, r["x.out"] .- cos.(r.time)))
    for (method, order) in (("euler", 1), ("heun", 2), ("rk4", 4))
        @test log2(worst(method, 0.02) / worst(method, 0.01)) ≈ order atol = 0.1
    end
    # The first Euler step can be done by hand.
    r = simulate(oscillator(); stop = 0.1, step = 0.1, method = "euler")
    @test r["x.out"] == [1, 1] && r["v.out"] == [0, -0.1]
end

@testset "steps are regular and repeatable" begin
    r = simulate(oscillator(); stop = 1, step = 0.1)
    @test r.time == [k / 10 for k in 0:10]
    @test simulate(oscillator(); stop = 1, step = 0.1).values == r.values
    @test simulate(oscillator(); stop = 0.25, step = 0.1).time == [0, 0.1, 0.2, 0.25]     # a shorter last step
    @test simulate(oscillator(); start = 1, stop = 2, step = 0.25).time ==
          [1, 1.25, 1.5, 1.75, 2]
end

@testset "jumps and samples" begin
    m = build(
        ["s" => Step(time = 0.3), "h" => ZeroOrderHold(0.2),
            "x" => Integrator(), "y" => Integrator()],
        ["s.out" => "x.in", "s.out" => "h.in", "h.out" => "y.in"])
    r = simulate(m; stop = 1, step = 0.1)
    @test r["x.out"][end] ≈ 0.7 && r["y.out"][end] ≈ 0.6
    @test count(==(0.3), r.time) == 2 && count(==(0.4), r.time) == 2

    # The motor demo, compared with the variable-step solver.
    demo = load_model(joinpath(pkgdir(SimulationLink), "examples", "digital_motor_control.toml"))
    fixed, exact = simulate(demo; stop = 2, step = 0.0005),
    simulate(demo; stop = 2, reltol = 1e-10, abstol = 1e-10)
    at(r, t) = r["motor.speed"][findlast(==(t), r.time)]
    @test all(k -> isapprox(at(fixed, k / 100), at(exact, k / 100); atol = 1e-4), 0:200)
end

@testset "limits, resets and delays" begin
    m = build(["c" => Constant(1), "x" => Integrator(; upper = 0.5)], ["c.out" => "x.in"])
    @test maximum(simulate(m; stop = 1, step = 0.03)["x.out"]) == 0.5
    m = build(
        ["c" => Constant(1), "x" => Integrator(; reset = "rising"),
            "full" => Compare(">="), "top" => Constant(0.5)],
        ["c.out" => "x.in", "x.out" => "full.in1",
            "top.out" => "full.in2", "full.out" => "x.reset"])
    r = simulate(m; stop = 1.25, step = 1 / 64)
    @test r["x.out"][end] ≈ 0.25 && maximum(r["x.out"]) ≈ 0.5
    m = build(["t" => Clock(), "d" => TimeDelay(0.25)], ["t.out" => "d.in"])
    r = simulate(m; stop = 1, step = 0.05)
    @test r["d.out"][end] ≈ 0.75 atol = 1e-9
    @test_throws "must not exceed 0.25" simulate(m; stop = 1, step = 0.5)
end

@testset "mistakes" begin
    m = build(["t" => Clock(), "h" => ZeroOrderHold(0.1)], ["t.out" => "h.in"])
    @test_throws "does not fit the sample times" simulate(m; stop = 1, step = 0.03)
    @test simulate(m; stop = 1, step = 0.05).time[end] == 1
    @test_throws "unknown method" simulate(m; stop = 1, step = 0.1, method = "rk5")
    @test_throws "must be positive" simulate(m; stop = 1, step = 0)
    @test_throws "use a longer step" simulate(m; stop = 1, step = 1e-9)
    fast = build(["x" => Integrator(1), "k" => Gain(-1000)], [
        "x.out" => "k.in", "k.out" => "x.in"])
    @test_throws "try a shorter one" simulate(fast; stop = 100, step = 0.1)
end

end
