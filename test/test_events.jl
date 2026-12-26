module EventTests

using SimulationLink, Test
using SimulationLink: inports

function build(blocks, connections)
    m = Model("test")
    foreach(b -> add!(m, b...), blocks)
    foreach(c -> connect!(m, c), connections)
    return m
end
exactly(m; stop) = simulate(m; stop, reltol = 1e-9, abstol = 1e-11)
# Whether both sides of a jump were recorded at this time.
jumps_at(r, t) = count(≈(t; atol = 1e-10), r.time) >= 2

@testset "blocks" begin
    for b in (Integrator([1, 2]; lower = 0, upper = [3][1], reset = "either"),
        Integrator(; reset = :rising),
        Derivative(), Derivative(0.1; size = (2,)), RateLimiter(-1, 2),
        RateLimiter(-1, 2; size = (2, 2)),
        TimeDelay(1), TimeDelay(0.5; x0 = [1, 2]), Switch(), Switch(2; size = (3,)), DeadZone(-1, 1),
        Compare("<="; size = (2,)), Logic("xor"; inputs = 3), Logic("not"),
        LowPassFilter(3), LowPassFilter(3, 0.1; size = (2,)),
        DiscreteIntegrator(0.1; reset = "falling", x0 = [1, 2]), DiscreteTransferFunction(
        [1], [
            1, -0.9], 0.1),
        DiscreteStateSpace([0 1; 0 0], [0, 1], [1 0], 0, 0.1; x0 = [1, 2]))
        @test check_block(b)
    end
    @test_throws "lower limit must be below" Integrator(; lower = 1, upper = 1)
    @test_throws "within the limits" Integrator(5; upper = 1)
    @test_throws "`reset` must be one of" Integrator(; reset = "sometimes")
    @test_throws "falling rate must be 0 or less" RateLimiter(1, 2)
    @test_throws "delay must be positive" TimeDelay(0)
    @test_throws "filter time must be positive" Derivative(0)
    @test_throws "cutoff must be positive" LowPassFilter(-1)
    @test_throws "unknown method" DiscreteIntegrator(1; method = "best")
    @test_throws "must not exceed" DeadZone(1, -1)
    @test_throws "unknown operator" Logic("maybe")
    @test_throws "unknown function" Compare("=")
end

@testset "integrator limits" begin
    m = build(
        [
            "u" => Step(time = 1, before = 2, after = -1), "x" =>
                Integrator(; lower = -0.5, upper = 1)],
        ["u.out" => "x.in"])
    r = exactly(m; stop = 4)
    exact(t) = t < 0.5 ? 2t : t < 1 ? 1.0 : max(2 - t, -0.5)
    @test r["x.out"] ≈ exact.(r.time) atol = 1e-9
    @test any(≈(0.5; atol = 1e-12), r.time) && any(≈(2.5; atol = 1e-12), r.time)
    @test extrema(r["x.out"]) == (-0.5, 1.0)

    # A trial step that lands exactly on the limit must not look like being held there.
    @test length(r.time) < 80
    m = build(
        ["u" => Constant(2), "x" => Integrator(; upper = 1),
            "y" => Integrator(; lower = -1), "minus" => Gain(-1)],
        ["u.out" => "x.in", "u.out" => "minus.in", "minus.out" => "y.in"])
    for method in ("euler", "heun", "rk4")
        r = simulate(m; stop = 1.5, step = 0.25, method)
        @test r["x.out"] ≈ min.(2 .* r.time, 1) && r["y.out"] ≈ max.(-2 .* r.time, -1)
    end
    # It is held from the start if it starts there.
    m = build(["u" => Constant(2), "x" => Integrator(1; upper = 1)], ["u.out" => "x.in"])
    @test all(==(1), simulate(m; stop = 1)["x.out"]) &&
          all(==(1), simulate(m; stop = 1, step = 0.25)["x.out"])

    # Each element has its own limits, and coarse tolerances change nothing.
    m = build(["u" => Constant([1, -2]), "x" => Integrator([0, 0]; lower = -1, upper = 1)], ["u.out" => "x.in"])
    r = simulate(m; stop = 2, maxstep = 2)
    @test r["x.out"][:, 1] ≈ min.(r.time, 1) && r["x.out"][:, 2] ≈ max.(-2 .* r.time, -1)

    # Held from t = pi/6, and released when the input changes sign at pi/2.
    m = build(["u" => Sine(phase = pi / 2), "x" => Integrator(; upper = 0.5)], ["u.out" => "x.in"])
    r = exactly(m; stop = 3)
    @test r["x.out"] ≈
          [t < pi / 6 ? sin(t) : t < pi / 2 ? 0.5 : sin(t) - 0.5 for t in r.time] atol = 1e-7
end

@testset "integrator reset" begin
    # An integrator that resets itself whenever it passes 1 makes a sawtooth.
    m = build(
        ["one" => Constant(1), "x" => Integrator(; reset = "rising"),
            "top" => Constant(1), "full" => Compare(">")],
        ["one.out" => "x.in", "x.out" => "full.in1",
            "top.out" => "full.in2", "full.out" => "x.reset"])
    r = exactly(m; stop = 3.5)
    @test r["x.out"][end] ≈ 0.5 atol = 1e-9
    @test all(t -> jumps_at(r, t), (1, 2, 3))
    @test maximum(r["x.out"]) ≈ 1 atol = 1e-9

    ends(reset) = exactly(
        build(
            [
                "one" => Constant(1), "s" => Sine(frequency = 2pi), "x" =>
                    Integrator(0.25; reset)],
            ["one.out" => "x.in", "s.out" => "x.reset"]);
        stop = 1.25)["x.out"][end]
    @test ends("rising") ≈ 0.25 + 0.25 atol = 1e-8       # at t = 0 and 1
    @test ends("falling") ≈ 0.25 + 0.75 atol = 1e-8      # at t = 0.5
    @test ends("either") ≈ 0.25 + 0.25 atol = 1e-8

    # A sampled signal can reset too.
    m = build(
        ["s" => Step(time = 0.5), "h" => ZeroOrderHold(0.2),
            "one" => Constant(1), "x" => Integrator(; reset = "rising")],
        ["s.out" => "h.in", "one.out" => "x.in", "h.out" => "x.reset"])
    @test exactly(m; stop = 1)["x.out"][end] ≈ 0.4 atol = 1e-9
end

@testset "switching is found exactly" begin
    # Integrals of signals with corners and jumps, with steps far longer than between them.
    integral(blocks, connections, from; stop) = simulate(
        build([blocks; "area" => Integrator()], [connections; from => "area.in"]);
        stop, reltol = 1e-8, abstol = 1e-10)["area.out"][end]
    s = "s" => Sine()
    @test integral([s, "b" => Abs()], ["s.out" => "b.in"], "b.out"; stop = 2pi) ≈ 4 atol = 1e-7
    @test integral([s, "b" => Saturation(-0.5, 0.5)], ["s.out" => "b.in"], "b.out"; stop = pi) ≈
          2 * (1 - cos(pi / 6)) + 0.5 * (pi - pi / 3) atol = 1e-7
    @test integral([s, "b" => DeadZone(-0.5, 0.5)], ["s.out" => "b.in"], "b.out"; stop = pi) ≈
          2 * cos(pi / 6) - 0.5 * (pi - pi / 3) atol = 1e-7
    @test integral([s, "h" => Constant(0.5), "b" => Compare(">")],
        ["s.out" => "b.in1", "h.out" => "b.in2"], "b.out"; stop = pi) ≈ 2pi / 3 atol = 1e-10
    @test integral([s, "b" => MathFunction("sign")], ["s.out" => "b.in"], "b.out"; stop = 4) ≈
          2pi - 4 atol = 1e-10
    @test integral(["t" => Clock(), "b" => MathFunction("floor")], ["t.out" => "b.in"], "b.out"; stop = 4) ≈
          6 atol = 1e-9
    @test integral([s, "b" => Formula("u > 0.5 ? 2 : -1")], ["s.out" => "b.u"], "b.out"; stop = pi) ≈
          pi atol = 1e-9
    @test integral([s, "t" => Clock(), "b" => Switch(2)],
        ["s.out" => "b.in2", "t.out" => "b.control", "t.out" => "b.in1"],
        "b.out"; stop = 3) ≈
          (1 - cos(2)) + 2.5 atol = 1e-7
end

@testset "endless switching still finishes" begin
    # x' = -sign(x) slides along x = 0 after t = 1.
    m = build(["x" => Integrator(1), "s" => MathFunction("sign"), "k" => Gain(-1)],
        ["x.out" => "s.in", "s.out" => "k.in", "k.out" => "x.in"])
    r = simulate(m; stop = 2)
    @test r.time[end] == 2 && abs(r["x.out"][end]) < 0.05
    @test length(r.time) < 10_000
end

@testset "logic" begin
    truth(op, a, b) = simulate(
        build(["a" => Constant(a), "b" => Constant(b), "l" => Logic(op)],
            ["a.out" => "l.in1", "b.out" => "l.in2"]);
        stop = 1)["l.out"][1]
    table(op) = [truth(op, a, b) for (a, b) in ((0, 0), (0, 1), (1, 0), (-2, 1))]
    @test table("and") == [0, 0, 0, 1] && table("or") == [0, 1, 1, 1] &&
          table("xor") == [0, 1, 1, 0]
    @test table("nand") == [1, 1, 1, 0] && table("nor") == [1, 0, 0, 0]
    @test length(inports(Logic("not"))) == 1
end

@testset "time delay" begin
    # x'(t) = -x(t - 1), with x = 1 before the start, has this solution.
    m = build(["x" => Integrator(1), "d" => TimeDelay(1; x0 = 1), "k" => Gain(-1)],
        ["x.out" => "d.in", "d.out" => "k.in", "k.out" => "x.in"])
    r = exactly(m; stop = 3)
    exact(t) = 1 - t + (t > 1) * (t - 1)^2 / 2 - (t > 2) * (t - 2)^3 / 6
    @test r["x.out"] ≈ exact.(r.time) atol = 1e-6

    # A jump comes out at exactly the right time.
    m = build(
        ["s" => Step(time = 0.3), "d" => TimeDelay(0.45; x0 = 0), "x" => Integrator()],
        ["s.out" => "d.in", "d.out" => "x.in"])
    r = simulate(m; stop = 2)
    @test r["x.out"][end] ≈ 1.25 atol = 1e-9
    @test jumps_at(r, 0.75) && Set(r["d.out"]) == Set([0.0, 1.0])

    m = build(["s" => Sine(frequency = 3), "d" => TimeDelay(0.5)], ["s.out" => "d.in"])
    r = simulate(m; stop = 5, maxstep = 0.02)
    late = r.time .> 0.5 + 1e-9
    @test r["d.out"][late] ≈ sin.(3 .* (r.time[late] .- 0.5)) atol = 1e-5
    @test all(==(0), r["d.out"][r.time .< 0.5])
end

@testset "rate limiter" begin
    m = build(["s" => Step(time = 1, after = 3), "r" => RateLimiter(-1, 2)], ["s.out" => "r.in"])
    r = simulate(m; stop = 4)
    @test r["r.out"] ≈ clamp.(2 .* (r.time .- 1), 0, 3) atol = 1e-9
    @test any(≈(2.5; atol = 1e-9), r.time)
    # A slow input passes unchanged, from its own starting value.
    m = build(["s" => Sine(phase = 1), "r" => RateLimiter(-1.01, 1.01)], ["s.out" => "r.in"])
    r = simulate(m; stop = 5)
    @test r["r.out"] ≈ sin.(r.time .+ 1) atol = 1e-9
    # cos(t) falls faster than 0.5 per second from t = pi/6, and is met again later.
    m = build(["s" => Sine(phase = pi / 2), "r" => RateLimiter(-0.5, 0.5)], ["s.out" => "r.in"])
    r = simulate(m; stop = 2, maxstep = 0.001)
    @test r["r.out"][end] ≈ cos(pi / 6) - 0.5 * (2 - pi / 6) atol = 2e-3
end

@testset "derivative and filters" begin
    m = build(
        ["t" => Clock(), "d" => Derivative(0.05), "f" => LowPassFilter(4),
            "one" => Constant(1), "g" => LowPassFilter(4, 0.1)],
        ["t.out" => "d.in", "one.out" => "f.in", "one.out" => "g.in"])
    r = exactly(m; stop = 1)
    @test r["d.out"] ≈ 1 .- exp.(-r.time ./ 0.05) atol = 1e-6
    @test r["f.out"] ≈ 1 .- exp.(-4 .* r.time) atol = 1e-6
    # The sampled filter agrees at the samples.
    for k in 0:10
        i = findlast(==(k / 10), r.time)
        @test r["g.out"][i] ≈ 1 - exp(-0.4k) atol = 1e-12
    end
    # A steady input has no derivative, not even at the start.
    r = simulate(build(["c" => Constant(5), "d" => Derivative()], ["c.out" => "d.in"]); stop = 1)
    @test all(==(0), r["d.out"])
end

@testset "sampled systems" begin
    at(r, name, k, T) = r[name][findlast(==(Float64(k * rationalize(T))), r.time)]
    area(method) = (
        r = simulate(
            build(["t" => Clock(), "x" => DiscreteIntegrator(0.1; method)], ["t.out" => "x.in"]);
            stop = 1);
        at(r, "x.out", 10, 0.1))
    @test area("forward") ≈ 0.45 && area("trapezoidal") ≈ 0.5
    @test area("backward") ≈ 0.55

    m = build(
        ["c" => Constant(1),
            "x" => DiscreteIntegrator(0.5; upper = 1.2, reset = "rising"),
            "s" => Step(time = 5)],
        ["c.out" => "x.in", "s.out" => "x.reset"])
    r = simulate(m; stop = 6)
    @test [at(r, "x.out", k, 0.5) for k in 0:12] ≈
          [0, 0.5, 1, 1.2, 1.2, 1.2, 1.2, 1.2, 1.2, 1.2, 0, 0.5, 1]

    m = build(
        ["c" => Constant(1), "f" => DiscreteTransferFunction([1], [1, -0.9], 0.1),
            "s" => DiscreteStateSpace(0.9, 1, 1, 0, 0.1)],
        ["c.out" => "f.in", "c.out" => "s.in"])
    r = simulate(m; stop = 2)
    @test [at(r, "f.out", k, 0.1) for k in 0:20] ≈ [10 * (1 - 0.9^k) for k in 0:20]
    @test r["s.out"] ≈ r["f.out"]
end

@testset "choosing and exporting signals" begin
    m = build(
        ["t" => Clock(), "one" => Mux(1),
            "g" => Gain([1 0; 2 0][:, 1:1]), "w" => ToWorkspace("speed")],
        ["t.out" => "one.in1", "one.out" => "g.in", "t.out" => "w.in"])
    r = simulate(m; stop = 1, save = ["g.out", "w.in"])
    @test Set(keys(r)) == Set(["g.out", "w.in"]) && size(r.values, 1) == 3
    @test r["g.out"] ≈ r.time .* [1 2] && r["w.in"] ≈ r.time
    @test_throws "cannot save `g.oops`" simulate(m; stop = 1, save = ["g.oops"])
    path = joinpath(mktempdir(), "out.csv")
    save_csv(path, r, ["w.in", "g.out"])
    lines = readlines(path)
    @test lines[1] == "time,w.in,g.out[1],g.out[2]" && length(lines) == length(r.time) + 1
    @test parse.(Float64, split(lines[end], ",")) ≈ [1, 1, 1, 2]
    @test_throws "not a valid variable name" ToWorkspace("a b")
end

end
