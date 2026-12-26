module TrimTests

using SimulationLink, Test

function build(blocks, connections)
    m = Model("test")
    foreach(b -> add!(m, b...), blocks)
    foreach(c -> connect!(m, c), connections)
    return m
end

# A pendulum with torque u: a'' = u - sin(a) - 0.2 a'.
function pendulum(; start = 0)
    build(
        ["u" => Constant(0), "sum" => Sum("+--"),
            "rate" => Integrator(), "angle" => Integrator(start),
            "sin" => Trigonometry("sin"), "friction" => Gain(0.2)],
        ["u.out" => "sum.in1", "sin.out" => "sum.in2", "friction.out" => "sum.in3",
            "sum.out" => "rate.in", "rate.out" => "angle.in",
            "angle.out" => "sin.in", "rate.out" => "friction.in"])
end

@testset "a pendulum" begin
    p = trim(pendulum(); free = ["u.out"], targets = ["angle.out" => 0.5])
    @test p["u.out"] ≈ sin(0.5) atol = 1e-12
    @test p["angle.out"] ≈ 0.5 && abs(p["rate.out"]) < 1e-12
    # A run from there stays there, although nothing is stored in the model.
    r = simulate(pendulum(); from = p, stop = 20)
    @test all(≈(0.5; atol = 1e-9), r["angle.out"])
    @test simulate(pendulum(); from = p, stop = 1, step = 0.01)["angle.out"][end] ≈ 0.5
    @test all(==(0), simulate(pendulum(); stop = 1)["u.out"])

    # The search finds the steady point near where it starts.
    @test trim(pendulum(; start = 0.3))["angle.out"] ≈ 0 atol = 1e-10
    @test trim(pendulum(; start = 3))["angle.out"] ≈ pi
    @test trim(pendulum(); guess = trim(pendulum(; start = 3)))["angle.out"] ≈ pi
    @test_throws "no steady point" trim(pendulum(); targets = ["angle.out" => 0.5])
    @test_throws "u.out" trim(pendulum(); free = ["u.out"], targets = [
        "u.out" => 2, "rate.out" => 0])
    @test occursin(r"u.out +0.47943 +found by trim", sprint(show, MIME("text/plain"), p))
end

@testset "a moving state" begin
    # A car: force balances drag at a steady speed, while the distance grows.
    car = build(
        ["force" => Inport(), "net" => Sum("+-"), "speed" => Integrator(1),
            "drag" => Formula("0.5 * v^2"; inputs = "v"), "distance" => Integrator()],
        ["force.out" => "net.in1", "drag.out" => "net.in2", "net.out" => "speed.in",
            "speed.out" => "drag.v", "speed.out" => "distance.in"])
    p = trim(car; free = ["force.out" => 10], targets = ["speed.out" => 20], moving = ["distance"])
    @test p["force.out"] ≈ 200
    r = simulate(car; from = p, stop = 3)
    @test r["distance.out"][end] ≈ 60 && all(≈(20), r["speed.out"])
    @test_throws "`moving`" trim(car; moving = ["distnce"])
    @test_throws "no signal named" trim(car; free = ["forse.out"])
    @test_throws "must be a scalar" trim(car; targets = ["speed.out" => [1, 2]])
end

@testset "vectors, limits and samples" begin
    m = build(
        ["u" => Constant([0, 0]), "s" => StateSpace([0 1; -2 -3], [1 0; 0 1], [1 0; 0 1])],
        ["u.out" => "s.in"])
    p = trim(m; free = ["u.out"], targets = ["s.out" => [3, 4]])
    @test p["u.out"] ≈ [-4, 18]

    # An integrator held at its limit is steady.
    m = build(["one" => Constant(1), "x" => Integrator(; upper = 2)], ["one.out" => "x.in"])
    @test trim(m; guess = operating_point(m; time = 3))["x.out"] == 2

    # The motor demo: at 100 rad/s with a load of 0.2 Nm, the current is (0.2 + b w) / Kt.
    demo = load_model(joinpath(pkgdir(SimulationLink), "examples", "digital_motor_control.toml"))
    p = trim(demo; time = 2)
    @test p["motor.speed"] ≈ 100 && p["motor.current"] ≈ 2.1 &&
          p["controller.voltage"] ≈ 12.1
    r = simulate(demo; from = p, start = 2, stop = 3)
    @test all(≈(100), r["motor.speed"])
    # In a run, a later change of a freed source still happens.
    m = build(["s" => Step(time = 1, after = 0.5), "f" => TransferFunction([1], [0.1, 1])], ["s.out" => "f.in"])
    r = simulate(m; from = trim(m; free = ["s.out"], targets = ["f.out" => 3]), stop = 4)
    @test r["f.out"][1] ≈ 3 && r["f.out"][end] ≈ 3.5
end

@testset "blocks with a memory" begin
    m = build(
        ["c" => Constant(2), "x" => Integrator(), "e" => Sum("+-"),
            "d" => TimeDelay(0.2), "r" => RateLimiter(-1, 1), "v" => Derivative()],
        ["c.out" => "e.in1", "d.out" => "e.in2", "e.out" => "x.in",
            "x.out" => "r.in", "r.out" => "d.in", "x.out" => "v.in"])
    p = trim(m)
    @test p["x.out"] ≈ 2 && p["d.out"] ≈ 2
    r = simulate(m; from = p, stop = 2)
    @test all(≈(2; atol = 1e-8), r["d.out"]) && all(≈(2; atol = 1e-8), r["x.out"])
    # A point reached by simulating is a starting point too.
    half = operating_point(m; time = 5)
    whole = simulate(m; stop = 8)
    @test simulate(m; from = half, start = 5, stop = 8)["x.out"][end] ≈ whole["x.out"][end] atol = 1e-3
end

end
